#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "air.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "fec/codec.hpp"
#include "phy/robust.hpp"
#include "rx/member_timing.hpp"

namespace ultra::rx {

namespace {

constexpr std::size_t kBefore = 9600;  // silence before the frame

struct Received {
    std::vector<dsp::Complex> analytic;
    double first;              // the frame's first symbol in it
    std::vector<float> clean;  // the frame as phy modulates it, the receiver's reference
};

// One frame alone through the air, as the receiver's analytic signal.
Received receive(Modulation modulation, fec::CodeSpec code, const test::Air& air,
                 std::uint64_t seed) {
    const std::vector<std::uint8_t> info = test::randomInfo(code.info_bits / 8, seed);
    std::vector<std::uint8_t> block(code.air_bits / 8);
    fec::Codec(code).encode(info, block);
    Received out{.analytic = {}, .first = 0.0, .clean = {}};
    phy::robustModem(Band::Wide, modulation).modulate(block, code.air_bits, 1.0, out.clean);
    std::vector<float> audio(kBefore, 0.0F);
    phy::robustModem(Band::Wide, modulation).modulate(block, code.air_bits, test::kPeak, audio);
    audio.resize(audio.size() + kBefore, 0.0F);
    const test::Heard heard = test::overTheAir(audio, air);
    dsp::AnalyticFilter filter({.transition_hz = 100.0, .stopband_db = 60.0}, kSampleRateHz);
    out.analytic.resize(heard.audio.size());
    filter.process(heard.audio, out.analytic);
    out.first = static_cast<double>(kBefore + heard.delay + filter.delaySamples());
    return out;
}

// The lag's error over seeds: mean and root mean square, read 40 samples early.
struct Spread {
    double mean = 0.0;
    double rms = 0.0;
    int found = 0;
};

Spread spread(Modulation modulation, fec::CodeSpec code, double snr_db, int seeds) {
    Spread out;
    for (int seed = 1; seed <= seeds; ++seed) {
        const auto s = static_cast<std::uint64_t>(seed);
        const Received rx = receive(modulation, code, {.snr_db = snr_db, .seed = s}, 100 + s);
        const std::optional<FrameTiming> timing = measureFrame(
            rx.analytic, rx.clean,
            {.first = rx.first - 40.0, .stride = 1024.0, .cfo_hz = 37.0, .reach = 100.0});
        if (!timing) continue;
        ++out.found;
        out.mean += timing->lag - 40.0;
        out.rms += (timing->lag - 40.0) * (timing->lag - 40.0);
    }
    out.mean /= std::max(1, out.found);
    out.rms = std::sqrt(out.rms / std::max(1, out.found));
    return out;
}

}  // namespace

// In AWGN with a 37 Hz dial offset, time a clean replica 40 samples early to within a
// sample at low SNR on both robust modems.
ULTRA_TEST(aFrameIsTimedWithinASampleAtItsFloor) {
    const Spread half = spread(test::kHalfSlot.modulation, test::kHalfSlot.code, -13.0, 8);
    CHECK(half.found == 8 && std::abs(half.mean) < 0.5 && half.rms < 1.0);
    const Spread dqpsk = spread(Modulation::Dqpsk, {.info_bits = 480, .air_bits = 1296}, -2.0, 8);
    CHECK(dqpsk.found == 8 && std::abs(dqpsk.mean) < 0.5 && dqpsk.rms < 1.0);
}

// A span that holds no block over the whole search gives no timing.
ULTRA_TEST(aFrameOutsideTheSpanIsNotTimed) {
    const Received rx =
        receive(test::kHalfSlot.modulation, test::kHalfSlot.code, {.snr_db = 10.0, .seed = 1}, 1);
    CHECK(!measureFrame(std::span(rx.analytic).first(5000), rx.clean,
                        {.first = rx.first, .stride = 1024.0, .cfo_hz = 37.0, .reach = 100.0}));
}

}  // namespace ultra::rx
