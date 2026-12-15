#include "robust_fer/self_test.hpp"

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <optional>
#include <stdexcept>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "robust_fer/frame.hpp"
#include "sweep_common/statistics.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"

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

// Decoded only by the block sent at member 0; found by any event at the chirp; the frame's event
// (the decoded one, else the first found) gives its iterations and reading.
void checkJudge() {
    using Kind = rx::RxEventKind;
    const std::vector<std::uint8_t> block{1, 2, 3};
    const std::vector<rx::RxEvent> other{event(Kind::FrameDecoded, {1, 2, 4}, 10'003, 0),
                                         event(Kind::FrameDecoded, {1, 2, 3}, 10'010, 1),
                                         event(Kind::FrameFailed, {}, 20'000, 0)};
    const FrameResult refused = judge(other, block, 10'000.0);
    check(!refused.decoded && refused.found && refused.iterations == 3,
          "another block or member is no decode, and the first event at the chirp is the frame's");
    std::vector<rx::RxEvent> events = other;
    events.push_back(event(Kind::FrameDecoded, {1, 2, 3}, 10'042, 0));
    const FrameResult decoded = judge(events, block, 10'000.0);
    check(decoded.decoded && decoded.found && decoded.iterations == 42 &&
              decoded.snr_read_db == 10.042,
          "the block sent at member 0 decodes the frame, its event the frame's");
    const FrameResult far = judge(std::vector<rx::RxEvent>{other.back()}, block, 10'000.0);
    check(!far.found && far.iterations == 0, "an event a tenth of a second off is another chirp's");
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
    check(first.decoded && first.found && first.iterations > 0, "a frame at 0 dB decodes");
    check(std::abs(std::pow(10.0, first.snr_read_db / 10.0) - 1.0) <= 4.0 * sigma,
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

}  // namespace

int selfTest() {
    checkWilson();
    checkCrossing();
    checkJudge();
    checkFrames();
    std::printf("self-test passed\n");
    return 0;
}

}  // namespace ultra::robustfer
