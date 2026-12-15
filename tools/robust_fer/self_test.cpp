#include "robust_fer/self_test.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <span>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/frame.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/read_budget.hpp"
#include "sim/air.hpp"
#include "sim/if_filter.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/statistics.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"
#include "wire/data_frame.hpp"
#include "wire/info_block.hpp"

namespace ultra::robustfer {

namespace {

void check(bool ok, const char* message) {
    if (!ok) throw std::runtime_error(message);
}

// 0 of 200 has the upper end z^2 / (n + z^2); k and n - k of n mirror each other.
void checkWilson() {
    const auto [low, high] = sweep::wilson(0, 200);
    check(low == 0.0 && std::abs(high - 0.018845) < 1e-5, "Wilson's interval of 0 in 200");
    const auto [low_half, high_half] = sweep::wilson(100, 200);
    check(std::abs(low_half + high_half - 1.0) < 1e-12, "Wilson's interval of 100 in 200");
}

// A curve given out of order: 50 % read at its grid point; 10 % between 100/200 and 0/200 (held at
// 0.5/200), logit-interpolated: -13 + ln(1/9) / ln(0.0025/0.9975) = -12.63312; past either edge.
void checkCrossing() {
    const std::array<sweep::FerPoint, 3> curve{{{.snr_db = -12.0, .failures = 0, .frames = 200},
                                                {.snr_db = -14.0, .failures = 200, .frames = 200},
                                                {.snr_db = -13.0, .failures = 100, .frames = 200}}};
    check(sweep::crossingDb(curve, 0.5) == -13.0, "the 50 % point on a grid point");
    check(std::abs(sweep::crossingDb(curve, 0.1) + 12.63312) < 1e-4, "the 10 % point");
    const std::array<sweep::FerPoint, 1> clean{{{.snr_db = -5.0, .failures = 0, .frames = 10}}};
    check(std::isinf(sweep::crossingDb(clean, 0.5)) && sweep::crossingDb(clean, 0.5) < 0.0,
          "a curve under the rate at its lowest point");
    const std::array<sweep::FerPoint, 2> lost{{{.snr_db = -5.0, .failures = 10, .frames = 10},
                                               {.snr_db = -4.0, .failures = 9, .frames = 10}}};
    check(std::isinf(sweep::crossingDb(lost, 0.5)) && sweep::crossingDb(lost, 0.5) > 0.0,
          "a curve over the rate at every point");
    check(std::isnan(sweep::crossingDb({}, 0.5)), "no points");
}

// An exact hit is its own crossing wherever it sits: 100 failures in 1,000 frames is exactly 10 %,
// on the last grid point and on a lone one. The FIRST fall through wins: a curve that bounces back
// to 10 % after falling under it crosses between -14 and -13 (logit interpolation, -13.07086),
// not at the later hit.
void checkExactCrossing() {
    const std::array<sweep::FerPoint, 3> last{{{.snr_db = -14.0, .failures = 1000, .frames = 1000},
                                               {.snr_db = -13.0, .failures = 500, .frames = 1000},
                                               {.snr_db = -12.0, .failures = 100, .frames = 1000}}};
    check(sweep::crossingDb(last, 0.1) == -12.0, "a hit on the last grid point");
    const std::array<sweep::FerPoint, 1> lone{{{.snr_db = -9.0, .failures = 100, .frames = 1000}}};
    check(sweep::crossingDb(lone, 0.1) == -9.0, "a hit on a lone grid point");
    const std::array<sweep::FerPoint, 3> bounce{
        {{.snr_db = -14.0, .failures = 1000, .frames = 1000},
         {.snr_db = -13.0, .failures = 50, .frames = 1000},
         {.snr_db = -12.0, .failures = 100, .frames = 1000}}};
    check(std::abs(sweep::crossingDb(bounce, 0.1) + 13.07086) < 1e-4, "the first fall through");
}

rx::RxEvent event(rx::RxEventKind kind, std::vector<std::uint8_t> info, SampleTime start,
                  std::size_t member) {
    rx::RxEvent out{};
    out.kind = kind;
    out.info = std::move(info);
    out.evidence.start = start;
    out.evidence.channel_snr_db = static_cast<double>(start) / 1000.0;
    out.outcome.iterations = static_cast<int>(start % 100);
    out.member = member;
    return out;
}

// A DATA block of the call, its payload all `fill`: sealed with `key`, its flags byte `flags`
// (0 is legal; a reserved bit makes a block whose CRC passes and whose content the wire refuses).
std::vector<std::uint8_t> dataBlock(std::uint8_t fill, std::uint32_t key, std::uint8_t flags = 0) {
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    const std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()), fill);
    wire::packData({.seq = 7, .offset = 0, .epoch_rebase = false, .move_epoch = 0}, payload,
                   content);
    content[0] = flags;
    std::vector<std::uint8_t> block(rx::kDataInfoBits / 8);
    wire::sealInfoBlock(content, key, block);
    return block;
}

// Blocks the wire refuses are no acceptance: one under another key, one whose content breaks the
// DATA layout; the block sent after them decodes the frame, its event the frame's.
void checkRefusedBlocks(const CallKeys& keys) {
    using Kind = rx::RxEventKind;
    const std::vector<std::uint8_t> sent = dataBlock(1, keys.data);
    check(wireAccepts(sent, keys), "the wire accepts a DATA block packed and sealed");
    const std::vector<rx::RxEvent> events{
        event(Kind::FrameDecoded, dataBlock(1, keys.data + 1), 10'003, 0),
        event(Kind::FrameDecoded, dataBlock(1, keys.data, 0x01), 10'004, 0),
        event(Kind::FrameDecoded, sent, 10'042, 0)};
    const FrameResult result = judge(events, sent, 10'000.0, keys);
    check(result.decoded && result.wrong_accepts == 0 && result.iterations == 42 &&
              result.snr_read_db == 10.042,
          "refused blocks are no acceptance; the block sent decodes the frame");
}

// The first acceptance decides: another block accepted first is a failed frame whatever follows,
// one accepted after the block sent leaves it decoded; each counts as a wrong acceptance.
void checkFirstAcceptance(const CallKeys& keys) {
    using Kind = rx::RxEventKind;
    const std::vector<std::uint8_t> sent = dataBlock(1, keys.data);
    const rx::RxEvent other = event(Kind::FrameDecoded, dataBlock(2, keys.data), 10'003, 0);
    const rx::RxEvent own = event(Kind::FrameDecoded, sent, 10'042, 0);
    const FrameResult late = judge(std::vector<rx::RxEvent>{other, own, own}, sent, 10'000.0, keys);
    check(!late.decoded && late.wrong_accepts == 1 && late.found && late.iterations == 3,
          "another block accepted first fails the frame; its first event at the chirp is its own");
    const FrameResult early = judge(std::vector<rx::RxEvent>{own, other}, sent, 10'000.0, keys);
    check(early.decoded && early.wrong_accepts == 1 && early.iterations == 42,
          "a block accepted after the one sent is a wrong acceptance of a decoded frame");
    const std::vector<rx::RxEvent> failed{event(Kind::FrameFailed, {}, 10'010, 0),
                                          event(Kind::FrameFailed, {}, 20'000, 0)};
    const FrameResult near = judge(failed, sent, 10'000.0, keys);
    check(!near.decoded && near.found && near.iterations == 10, "a failed event at the chirp");
    const FrameResult far = judge(std::span(failed).last(1), sent, 10'000.0, keys);
    check(!far.found && far.iterations == 0, "an event a tenth of a second off is another chirp's");
}

// Frames end to end: DQPSK R1/4 at 0 dB AWGN decodes, its chirp's SNR reading within 4 of its
// law's standard deviations of the plan's SNR (connect_sweep's truth bound), the same for the same
// seed; nothing decodes at -40 dB.
void checkFrames() {
    const FrameSetup setup{.rung = RungCode{3},
                           .modem = Modulation::Dqpsk,
                           .fading = std::nullopt,
                           .snr_db = 0.0,
                           .dial_hz = 7.3,
                           .clock_ppm = 0.0};
    const FrameRunner runner(setup);
    const FrameResult first = runner.run(1);
    const double sigma = sync::chirpSnrReadingSigma(sync::kWideChirp, 1.0);
    check(first.decoded && first.found && first.iterations > 0 && first.wrong_accepts == 0,
          "a frame at 0 dB decodes");
    check(std::abs(std::pow(10.0, first.snr_read_db / 10.0) - 1.0) <= 4.0 * sigma,
          "the chirp reads the plan's SNR");
    const FrameResult again = runner.run(1);
    check(again.decoded == first.decoded && again.iterations == first.iterations &&
              again.snr_read_db == first.snr_read_db,
          "a frame is its seed's alone");
    const FrameRunner deaf(FrameSetup{.rung = RungCode{3},
                                      .modem = Modulation::Dqpsk,
                                      .fading = std::nullopt,
                                      .snr_db = -40.0,
                                      .dial_hz = 7.3,
                                      .clock_ppm = 0.0});
    check(!deaf.run(1).decoded, "nothing decodes at -40 dB");
}

// The spread modem takes rung 1's DATA slot: the station's shapes in its order, only that one
// changed; rung 1 on its own modem leaves the station's shapes as they are.
void checkSlotSwap() {
    const std::vector<rx::RobustShape> station = engine::stationShapes();
    const RungCode rung{1};
    const rx::RobustShape own = rx::robustDataShape(*rungOfCode(rung));
    const rx::RobustShape spread = dataShapeOn(rung, Modulation::Spread);
    const auto is_own = [&own](const rx::RobustShape& s) { return rx::sameShape(s, own); };
    check(std::ranges::count_if(station, is_own) == 1, "a station holds rung 1's DATA slot once");
    const std::vector<rx::RobustShape> swapped = receiverShapes(rung, spread);
    std::size_t changed = 0;
    for (std::size_t s = 0; s < station.size() && s < swapped.size(); ++s) {
        changed += rx::sameShape(swapped[s], is_own(station[s]) ? spread : station[s]) ? 0 : 1;
    }
    check(swapped.size() == station.size() && changed == 0, "the spread modem takes rung 1's slot");
    const std::vector<rx::RobustShape> same = receiverShapes(rung, own);
    check(std::ranges::equal(same, station, rx::sameShape), "rung 1 on 16-FSK keeps the station's");
}

// --read-budget reaches rx's pass cap (rx.md, Read budget), at the station's 16-FSK costs. A rung-1
// frame far under its floor (-16 dB AWGN) is refused after every pass unbudgeted; a budget of its
// read alone runs no later pass, and the integer rule's edge holds: R + 7 P affords the seven later
// passes (the unbudgeted frame exactly), R + 7 P - 1 six.
void checkReadBudget() {
    constexpr SampleTime kRead = 3541;
    constexpr SampleTime kPass = 339;
    FrameSetup setup{.rung = RungCode{1},
                     .modem = Modulation::Fsk16,
                     .fading = std::nullopt,
                     .snr_db = -16.0,
                     .dial_hz = 7.3,
                     .clock_ppm = 0.0};
    const FrameResult unbudgeted = FrameRunner(setup).run(1);
    const auto budgeted = [&setup](SampleTime bound) {
        setup.read_budget =
            rx::ReadBudget{.decode_bound = bound, .robust = {.read = kRead, .pass = kPass}};
        return FrameRunner(setup).run(1);
    };
    const FrameResult read_alone = budgeted(kRead);
    const FrameResult seven = budgeted(kRead + 7 * kPass);
    const FrameResult six = budgeted(kRead + 7 * kPass - 1);
    check(unbudgeted.found && !unbudgeted.decoded,
          "a 16-FSK frame refused at -16 dB, its chirp found");
    check(seven.decoded == unbudgeted.decoded && seven.iterations == unbudgeted.iterations,
          "a budget of the read and seven passes runs the unbudgeted frame");
    check(six.iterations < seven.iterations, "one sample less runs one pass less");
    check(!read_alone.decoded && read_alone.iterations < six.iterations,
          "a budget of the read alone runs no later pass");
}

// --if-filter (sweep::parseIfFilter): #248's 2.4 kHz filter tilted -6 dB parses whole, named as
// rows and outcomes name it, its skirt and tilt at their defaults when not given; a fifth field is
// refused. It is the receiving station's (stationConfigs), the sender's radio unfiltered, and a
// 16-FSK rung-1 frame at -10 dB AWGN decodes through it. (A filter's stopband cannot show itself
// here: it takes the noise down with the signal, and rx reads no absolute level.)
void checkIfFilter() {
    const std::optional<sim::IfFilter> ssb = sweep::parseIfFilter("300,2700,150,-6");
    check(ssb && ssb->config().low_hz == 300.0 && ssb->config().high_hz == 2700.0 &&
              ssb->config().transition_hz == 150.0 && ssb->config().tilt_db == -6.0 &&
              sweep::ifFilterText(ssb) == "300-2700 Hz skirt 150 Hz tilt -6 dB",
          "the 2.4 kHz filter tilted -6 dB");
    const std::optional<sim::IfFilter> edges = sweep::parseIfFilter("300,2700");
    check(edges && sweep::ifFilterText(edges) == "300-2700 Hz" &&
              sweep::ifFilterText(std::nullopt) == "none",
          "the edges alone, at the default skirt and no tilt");
    check(!sweep::parseIfFilter("300,2700,150,-6,1"), "a fifth field is refused");
    const FrameSetup setup{.rung = RungCode{1},
                           .modem = Modulation::Fsk16,
                           .fading = std::nullopt,
                           .snr_db = -10.0,
                           .dial_hz = 7.3,
                           .clock_ppm = 0.0,
                           .if_filter = ssb};
    const std::array<sim::StationConfig, 2> stations = stationConfigs(setup);
    check(!stations[0].receiver.if_filter && stations[1].receiver.if_filter &&
              stations[1].receiver.if_filter->config().tilt_db == -6.0,
          "the receiving station's filter, the sender's none");
    check(FrameRunner(setup).run(1).decoded, "a frame decodes through the 2.4 kHz filter");
}

}  // namespace

int selfTest() {
    checkWilson();
    checkCrossing();
    checkExactCrossing();
    checkRefusedBlocks(callKeys());
    checkFirstAcceptance(callKeys());
    checkFrames();
    checkSlotSwap();
    checkReadBudget();
    checkIfFilter();
    std::printf("self-test passed\n");
    return 0;
}

}  // namespace ultra::robustfer
