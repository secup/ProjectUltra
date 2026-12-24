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
#include <string>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "engine/station_impl.hpp"
#include "robust_fer/control.hpp"
#include "robust_fer/frame.hpp"
#include "robust_fer/plan.hpp"
#include "rx/data_shape.hpp"
#include "rx/frame_span.hpp"
#include "rx/read_budget.hpp"
#include "sim/air.hpp"
#include "sim/if_filter.hpp"
#include "sweep_common/if_filter.hpp"
#include "sweep_common/statistics.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"
#include "tx/control_tx.hpp"
#include "wire/control_frame.hpp"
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

// Rung `code`'s DATA frame shape.
rx::RobustShape dataShape(std::uint8_t code) {
    return rx::robustDataShape(*rungOfCode(RungCode{code}));
}

rx::RxEvent event(rx::RxEventKind kind, std::vector<std::uint8_t> info, SampleTime start,
                  std::size_t member, rx::RobustShape shape = dataShape(2)) {
    rx::RxEvent out{};
    out.kind = kind;
    out.modulation = shape.modulation;
    out.code = shape.code;
    out.info = std::move(info);
    out.evidence.start = start;
    out.evidence.channel_snr_db = static_cast<double>(start) / 1000.0;
    out.outcome.iterations = static_cast<int>(start % 100);
    out.member = member;
    return out;
}

// A DATA block of the call, its payload all `fill`: sealed with `key`, its flags byte `flags`
// (0 is legal; partial without its pad mark is a block whose CRC passes and the wire refuses).
std::vector<std::uint8_t> dataBlock(std::uint8_t fill, std::uint32_t key, std::uint8_t flags = 0) {
    std::vector<std::uint8_t> content(wire::contentBytes(rx::kDataInfoBits / 8));
    const std::vector<std::uint8_t> payload(wire::dataCapacityBytes(content.size()), fill);
    wire::packData({.seq = 7, .offset = 0, .from_origin = wire::kFarFromOrigin, .move_epoch = 0},
                   payload, content);
    content[0] = flags;
    std::vector<std::uint8_t> block(rx::kDataInfoBits / 8);
    wire::sealInfoBlock(content, key, block);
    return block;
}

// Blocks the wire refuses are no acceptance: one under another key, one whose content breaks the
// DATA layout; the block sent after them decodes the frame, its event the frame's.
void checkRefusedBlocks(const DataCall& call) {
    using Kind = rx::RxEventKind;
    const std::vector<std::uint8_t> sent = dataBlock(1, call.data);
    check(wireAccepts(sent, dataShape(2), call), "the wire accepts a DATA block packed and sealed");
    constexpr std::uint8_t kPartial = 0x20;  // the fill's 0x01 is then no pad mark
    check(!wireAccepts(dataBlock(1, call.data, kPartial), dataShape(2), call),
          "the wire refuses a partial DATA block without its mark");
    check(wireAccepts(dataBlock(1, call.data, 0x01), dataShape(2), call),
          "every distance from an epoch's start is legal");
    const std::vector<rx::RxEvent> events{
        event(Kind::FrameDecoded, dataBlock(1, call.data + 1), 10'003, 0),
        event(Kind::FrameDecoded, dataBlock(1, call.data, kPartial), 10'004, 0),
        event(Kind::FrameDecoded, sent, 10'042, 0)};
    const FrameResult result = judge(events, sent, 10'000.0, call, dataShape(2));
    check(result.decoded && result.wrong_accepts == 0 && result.iterations == 42 &&
              result.snr_read_db == 10.042,
          "refused blocks are no acceptance; the block sent decodes the frame");
}

// The first acceptance decides: another block accepted first is a failed frame whatever follows,
// one accepted after the block sent leaves it decoded; each counts as a wrong acceptance.
void checkFirstAcceptance(const DataCall& call) {
    using Kind = rx::RxEventKind;
    const std::vector<std::uint8_t> sent = dataBlock(1, call.data);
    const rx::RxEvent other = event(Kind::FrameDecoded, dataBlock(2, call.data), 10'003, 0);
    const rx::RxEvent own = event(Kind::FrameDecoded, sent, 10'042, 0);
    const FrameResult late =
        judge(std::vector<rx::RxEvent>{other, own, own}, sent, 10'000.0, call, dataShape(2));
    check(!late.decoded && late.wrong_accepts == 1 && late.found && late.iterations == 3,
          "another block accepted first fails the frame; its first event at the chirp is its own");
    const FrameResult early =
        judge(std::vector<rx::RxEvent>{own, other}, sent, 10'000.0, call, dataShape(2));
    check(early.decoded && early.wrong_accepts == 1 && early.iterations == 42,
          "a block accepted after the one sent is a wrong acceptance of a decoded frame");
    const std::vector<rx::RxEvent> failed{event(Kind::FrameFailed, {}, 10'010, 0),
                                          event(Kind::FrameFailed, {}, 20'000, 0)};
    const FrameResult near = judge(failed, sent, 10'000.0, call, dataShape(2));
    check(!near.decoded && near.found && near.iterations == 10, "a failed event at the chirp");
    const FrameResult far = judge(std::span(failed).last(1), sent, 10'000.0, call, dataShape(2));
    check(!far.found && far.iterations == 0, "an event a tenth of a second off is another chirp's");
}

// A Disconnect closes the search even when the listener expects DATA. Its code and the
// callee's seal both matter: the short call carries as many information bits at another code.
void checkControlBeforeData(const DataCall& call) {
    using Kind = rx::RxEventKind;
    const auto from = wire::hashCallsign(stationCall(kSender));
    const auto to = wire::hashCallsign(stationCall(kReceiver));
    const wire::ControlFrame frame{1, from, to, wire::Disconnect{}};
    const auto disconnect = controlBlock(frame);
    const auto sent = dataBlock(1, call.data);
    const rx::RobustShape control{
        tx::kControlModulation, tx::controlCode(tx::kControlModulation, wire::kShortContentBytes)};
    const auto pair = wire::callPairKey(from, to, wire::callsignKey(stationCall(kReceiver)));
    check(call.data == wire::dataKey(pair, frame.seq), "DATA belongs to the callee's first call");
    check(call.accepts(disconnect, control.code) && call.accepts(sent, dataShape(2).code),
          "the receiver tries both the peer's control and DATA keys on one chirp");
    const auto other = event(Kind::FrameDecoded, disconnect, 10'003, 0, control);
    const auto own = event(Kind::FrameDecoded, sent, 10'042, 0);
    const auto first = judge(std::array{other, own}, sent, 10'000.0, call, dataShape(2));
    check(!first.decoded && first.wrong_accepts == 1 && !first.reading,
          "an accepted Disconnect before DATA rules out success");
    const auto last = judge(std::array{own, other}, sent, 10'000.0, call, dataShape(2));
    check(last.decoded && last.wrong_accepts == 1 && last.reading,
          "an accepted Disconnect after DATA counts without reversing success");
    auto wrong_code = other;
    wrong_code.code = tx::kShortCallCodes.front().spec;
    auto wrong_seal = other;
    wrong_seal.info = controlBlock(frame, wire::callsignKey(stationCall(kSender)));
    check(
        !call.accepts(disconnect, wrong_code.code) && !call.accepts(wrong_seal.info, control.code),
        "neither the wrong code nor the wrong callee can stop rx");
    const auto valid =
        judge(std::array{wrong_code, wrong_seal, own}, sent, 10'000.0, call, dataShape(2));
    check(valid.decoded && valid.wrong_accepts == 0, "neither refused control closes the search");
    const auto other_rung = event(Kind::FrameDecoded, sent, 10'003, 0, dataShape(3));
    const auto wrong = judge(std::array{other_rung, own}, sent, 10'000.0, call, dataShape(2));
    check(!wrong.decoded && wrong.wrong_accepts == 1 && !wrong.reading,
          "identical bytes accepted on a different rung are not the transmitted frame");
}

// The frame's reading is its event's evidence at the frame's own shape: a failed event at the chirp
// read as rung 2's shape gives its information and carrier SNR; judged as rung 3's frame, none (a
// reading on another modem's scale); no event at the chirp, none.
void checkReading(const DataCall& call) {
    const rx::RobustShape spread = dataShape(2);
    rx::RxEvent failed = event(rx::RxEventKind::FrameFailed, {}, 10'010, 0);
    failed.evidence.bit_information = 0.42;
    failed.evidence.carrier_snr_db = 7.5;
    const std::vector<std::uint8_t> sent = dataBlock(1, call.data);
    const std::span<const rx::RxEvent> one(&failed, 1);
    const FrameResult own = judge(one, sent, 10'000.0, call, spread);
    check(own.reading && own.reading->bit_information == 0.42 && own.reading->carrier_snr_db == 7.5,
          "an event at the frame's shape gives its reading");
    check(!judge(one, sent, 10'000.0, call, dataShape(3)).reading,
          "an event at another shape gives none");
    check(!judge(one.subspan(1), sent, 10'000.0, call, spread).reading, "no event, no reading");
}

// Frames end to end: DQPSK R1/4 at 0 dB AWGN decodes, its chirp's SNR reading within 4 of its
// law's standard deviations of the plan's SNR (connect_sweep's truth bound), the same for the same
// seed; nothing decodes at -40 dB.
void checkFrames() {
    const FrameSetup setup{.rung = RungCode{3},
                           .fading = std::nullopt,
                           .snr_db = 0.0,
                           .dial_hz = 7.3,
                           .clock_ppm = 0.0};
    const FrameRunner runner(setup);
    const FrameResult first = runner.run(1);
    const double sigma = sync::chirpSnrReadingSigma(sync::kWideChirp, 1.0);
    check(first.decoded && first.found && first.iterations > 0 && first.wrong_accepts == 0,
          "a frame at 0 dB decodes");
    check(first.reading && first.reading->bit_information > 0.0 &&
              std::isfinite(first.reading->carrier_snr_db),
          "a decoded frame has its reading");
    check(std::abs(powerRatioFromDb(first.snr_read_db) - 1.0) <= 4.0 * sigma,
          "the chirp reads the plan's SNR");
    const FrameResult again = runner.run(1);
    check(again.decoded == first.decoded && again.iterations == first.iterations &&
              again.snr_read_db == first.snr_read_db,
          "a frame is its seed's alone");
    const FrameRunner deaf(FrameSetup{.rung = RungCode{3},
                                      .fading = std::nullopt,
                                      .snr_db = -40.0,
                                      .dial_hz = 7.3,
                                      .clock_ppm = 0.0});
    check(!deaf.run(1).decoded, "nothing decodes at -40 dB");
}

// --read-budget reaches rx's pass cap (rx.md, Read budget), at the station's spread costs. A rung-2
// (spread R3/7) frame under its floor (-15 dB AWGN) is refused after every pass unbudgeted; a
// budget of its read alone runs no later pass, and the integer rule's edge holds: R + 7 P affords
// the seven later passes (the unbudgeted frame exactly), R + 7 P - 1 six.
void checkReadBudget() {
    constexpr SampleTime kRead = 13838;
    constexpr SampleTime kPass = 785;
    FrameSetup setup{.rung = RungCode{2},
                     .fading = std::nullopt,
                     .snr_db = -15.0,
                     .dial_hz = 7.3,
                     .clock_ppm = 0.0};
    const FrameResult unbudgeted = FrameRunner(setup).run(1);
    const auto budgeted = [&setup](SampleTime bound) {
        setup.read_budget = rx::ReadBudget{
            .decode_bound = bound, .robust = rx::sameForEveryModem({.read = kRead, .pass = kPass})};
        return FrameRunner(setup).run(1);
    };
    const FrameResult read_alone = budgeted(kRead);
    const FrameResult seven = budgeted(kRead + 7 * kPass);
    const FrameResult six = budgeted(kRead + 7 * kPass - 1);
    check(unbudgeted.found && !unbudgeted.decoded,
          "a spread frame refused at -15 dB, its chirp found");
    check(seven.decoded == unbudgeted.decoded && seven.iterations == unbudgeted.iterations,
          "a budget of the read and seven passes runs the unbudgeted frame");
    check(six.iterations < seven.iterations, "one sample less runs one pass less");
    check(!read_alone.decoded && read_alone.iterations < six.iterations,
          "a budget of the read alone runs no later pass");
}

// --if-filter (sweep::parseIfFilter): a 2.4 kHz filter tilted -6 dB parses whole, named as
// rows and outcomes name it, its skirt and tilt at their defaults when not given; a fifth field is
// refused. It is the receiving station's (stationConfigs), the sender's radio unfiltered, and a
// rung-1 (spread) frame at -10 dB AWGN decodes through it. (A filter's stopband cannot show itself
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
                           .fading = std::nullopt,
                           .snr_db = -10.0,
                           .dial_hz = 7.3,
                           .clock_ppm = 0.0,
                           .if_filter = ssb};
    const std::array<sim::StationConfig, 2> stations = stationConfigs(setup);
    const std::optional<sim::IfFilter>& heard = stations[1].receiver.if_filter;
    check(!stations[0].receiver.if_filter && heard.has_value() && heard->config().tilt_db == -6.0,
          "the receiving station's filter, the sender's none");
    check(FrameRunner(setup).run(1).decoded, "a frame decodes through the 2.4 kHz filter");
}

// The short chirp's prior options: a centre off the truth, a wider bound and the prior from the
// frame before are arms of their own, on a short arm only, inside their bounds.
void checkShortChirpPlans() {
    // The prior's centre: only on a short arm, inside its bound, its arm named by its sign.
    const auto plan = [](std::vector<std::string> args) {
        for (const char* base : {"--rung", "3", "--snr-db", "0"})
            args.emplace_back(base);
        return planOf(args);
    };
    const auto off = plan({"--chirp", "short", "--prior-error-hz", "-5.3"});
    check(off && off->prior_error_hz == -5.3 && off->tx_label == "station.short.priorm5.3" &&
              setupOf(*off, RungCode{3}).prior_error_hz == -5.3,
          "a prior at its bound's edge is an arm of its own");
    const auto centred = plan({"--chirp", "short", "--prior-error-hz", "0"});
    check(centred && centred->tx_label == "station.short", "a centred prior is the short arm");
    check(
        !plan({"--prior-error-hz", "1"}) && !plan({"--chirp", "short", "--prior-error-hz", "5.4"}),
        "a prior error needs the short chirp and stays inside the bound");
    const auto previous = plan({"--chirp", "short", "--prior", "previous"});
    const auto previous_full = plan({"--prior", "previous"});
    check(previous && previous->tx_label == "station.short.previous" &&
              setupOf(*previous, RungCode{3}).prior_previous && previous_full &&
              previous_full->tx_label == "station" && previous_full->prior_previous,
          "the prior from the frame before is an arm on either chirp");
    check(!plan({"--chirp", "short", "--prior", "previous", "--prior-error-hz", "1"}) &&
              !plan({"--prior", "nearby"}),
          "a prior from the frame before takes no error of its own; centred or previous only");
    // The centred prior's bound: an arm of its own on the short chirp, under the short chirp's own
    // phantom bound (19.2 Hz), a prior error inside it; the frame is read over it.
    const auto wide = plan({"--chirp", "short", "--prior-bound-hz", "19", "--prior-error-hz", "8"});
    check(wide && wide->tx_label == "station.short.priorp8.bound19" &&
              setupOf(*wide, RungCode{3}).prior_bound_hz == 19.0 && centred &&
              !setupOf(*centred, RungCode{3}).prior_bound_hz,
          "a prior's bound is an arm of its own, its error inside it");
    // Unless given, a band's: 5.3 Hz wideband, 1 Hz at 500 Hz, inside each short chirp's own.
    const auto narrow = [](const char* error_hz) {
        return planOf(std::vector<std::string>{"--rung", "2", "--snr-db", "0", "--band", "narrow",
                                               "--chirp", "short", "--prior-error-hz", error_hz});
    };
    check(narrow("0.9") && !narrow("1.1") &&
              plan({"--chirp", "short", "--prior-error-hz", "5.2"}) &&
              !plan({"--chirp", "short", "--prior-error-hz", "5.4"}),
          "a prior's bound is its band's");
    check(!plan({"--prior-bound-hz", "10"}) &&
              !plan({"--chirp", "short", "--prior-bound-hz", "19.2"}) &&
              !plan({"--chirp", "short", "--prior-bound-hz", "0"}) &&
              !plan({"--chirp", "short", "--prior-bound-hz", "10", "--prior-error-hz", "10.5"}) &&
              !plan({"--chirp", "short", "--prior", "previous", "--prior-bound-hz", "10"}),
          "a bound needs the short chirp's centred prior and stays under its own phantom bound");
}

// --chirp short: a frame behind the short chirp, named at the receiver's prior, decodes at 0 dB
// AWGN as its full-chirp twin does, its chirp found.
void checkShortChirp() {
    const FrameSetup setup{.rung = RungCode{3},
                           .fading = std::nullopt,
                           .snr_db = 0.0,
                           .dial_hz = 7.3,
                           .clock_ppm = 0.0,
                           .chirp = sync::ChirpLength::Short};
    const FrameResult short_frame = FrameRunner(setup).run(1);
    check(short_frame.decoded && short_frame.found && short_frame.wrong_accepts == 0,
          "a frame behind the short chirp decodes at 0 dB");
    // A spread frame 15 Hz off its prior is found only by a search over the 19 Hz bound given.
    FrameSetup far = setup;
    far.rung = RungCode{2};
    far.prior_error_hz = 15.0;
    check(!FrameRunner(far).run(1).decoded, "a frame past its prior's bound is not read");
    far.prior_bound_hz = 19.0;
    check(FrameRunner(far).run(1).decoded, "a short frame is read over its prior's bound");
    // The frame before decodes at 0 dB: the short frame is read at the station's prior from it,
    // the frame before's own bound grown by the dial's drift to the named frame's latest start. The
    // short frame measures the sender anew, so what it reports is no wider than what a full chirp
    // leaves. At -40 dB nothing before decodes and no prior is kept.
    FrameSetup kept = setup;
    kept.prior_previous = true;
    const FrameResult after = FrameRunner(kept).run(1);
    check(after.heard_previous && after.decoded && after.heard &&
              after.heard->span_hz < sync::phantomBoundHz(sync::kWideChirp),
          "a short frame after a decoded one is read at the prior kept from it");
    kept.snr_db = -40.0;
    check(!FrameRunner(kept).run(1).heard_previous, "no prior after a frame that failed");
}

}  // namespace

int selfTest() {
    checkWilson();
    const DataCall call = dataCall(RungCode{2});
    checkRefusedBlocks(call);
    checkFirstAcceptance(call);
    checkControlBeforeData(call);
    checkReading(call);
    checkFrames();
    checkReadBudget();
    checkIfFilter();
    checkShortChirpPlans();
    checkShortChirp();
    std::printf("self-test passed\n");
    return 0;
}

}  // namespace ultra::robustfer
