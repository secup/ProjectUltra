#include <algorithm>
#include <cmath>
#include <numbers>
#include <vector>

#include "check.hpp"
#include "dsp/kaiser.hpp"
#include "dsp/resampler.hpp"

namespace ultra::dsp {

namespace {

constexpr double kFs = 48000.0;
constexpr ResamplerDesign kDesign{.passband_hz = 4000.0, .error_db = 60.0};
// The design's promise (60 dB), plus the float output's rounding.
constexpr double kPromise = 1e-3 + 1e-6;

std::vector<float> tone(double frequency_hz, std::size_t length) {
    std::vector<float> samples(length);
    for (std::size_t n = 0; n < length; ++n) {
        samples[n] = static_cast<float>(
            std::cos(2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kFs + 0.3));
    }
    return samples;
}

std::vector<float> resample(double step, const std::vector<float>& input) {
    Resampler resampler(kDesign, kFs, step);
    std::vector<float> output;
    resampler.process(input, output);
    return output;
}

// The largest difference between the output and the tone read at the output's positions, after
// the stream's start has left the kernel.
double worstToneError(double frequency_hz, double step) {
    const std::vector<float> output = resample(step, tone(frequency_hz, 20000));
    double worst = 0.0;
    for (std::size_t m = 100; m < output.size(); ++m) {
        const double position = static_cast<double>(m) * step;
        const double expected =
            std::cos(2.0 * std::numbers::pi * frequency_hz * position / kFs + 0.3);
        worst = std::max(worst, std::abs(static_cast<double>(output[m]) - expected));
    }
    return worst;
}

}  // namespace

ULTRA_TEST(kaiserWindowBasics) {
    CHECK_NEAR(besselI0(0.0), 1.0, 1e-15);
    CHECK_NEAR(besselI0(1.0), 1.2660658777520082, 1e-14);
    const KaiserWindow window(5.0);
    CHECK_NEAR(window(0.0), 1.0, 1e-15);
    CHECK_NEAR(window(1.0), 1.0 / besselI0(5.0), 1e-15);
    CHECK_NEAR(window(1.5), 0.0, 0.0);
}

ULTRA_TEST(designKeepsItsPromise) {
    const std::size_t half_width = resamplerHalfWidth(kDesign, kFs);
    CHECK(resamplerWorstError(half_width, kDesign, kFs) <=
          std::pow(10.0, -kDesign.error_db / 20.0));
    // One tap fewer misses it, so the length is the smallest that keeps the promise.
    CHECK(resamplerWorstError(half_width - 1, kDesign, kFs) >
          std::pow(10.0, -kDesign.error_db / 20.0));
}

ULTRA_TEST(unitStepIsTheInput) {
    const std::vector<float> input = tone(1234.0, 1000);
    const std::vector<float> output = resample(1.0, input);
    CHECK(output.size() == input.size() - resamplerHalfWidth(kDesign, kFs));
    for (std::size_t m = 0; m < output.size(); ++m)
        CHECK_NEAR(output[m], input[m], 1e-6);
}

ULTRA_TEST(tonesInThePassbandKeepThePromise) {
    for (const double step : {1.0 + 1e-4, 1.0 / (1.0 + 1e-4), 1.0 + 3e-3}) {
        for (const double frequency_hz : {300.0, 2900.0, 3990.0}) {
            CHECK(worstToneError(frequency_hz, step) <= kPromise);
        }
    }
}

ULTRA_TEST(toneAboveThePassbandBreaksThePromise) {
    // A tone in the sinc's transition: the test can fail.
    CHECK(worstToneError(21000.0, 1.0 + 1e-4) > kPromise);
}

ULTRA_TEST(clockOffsetSetsTheOutputCount) {
    // A card 50 ppm slow reads 10 s of input in about 24 fewer samples: output m exists once
    // input floor(m * step) + halfWidth() has arrived.
    const double step = 1.0 + 50e-6;
    const std::vector<float> input(480000, 0.0f);
    const auto width = static_cast<double>(resamplerHalfWidth(kDesign, kFs));
    const auto expected =
        static_cast<std::size_t>(std::ceil((static_cast<double>(input.size()) - width) / step));
    CHECK(resample(step, input).size() == expected);
}

ULTRA_TEST(resamplerIgnoresChunking) {
    const double step = 1.0 - 7e-5;
    const std::vector<float> input = tone(777.0, 30000);
    const std::vector<float> whole = resample(step, input);
    for (const std::size_t chunk : {1u, 7u, 333u}) {
        Resampler resampler(kDesign, kFs, step);
        std::vector<float> chunked;
        for (std::size_t start = 0; start < input.size(); start += chunk) {
            const std::size_t count = std::min(chunk, input.size() - start);
            resampler.process(std::span(input).subspan(start, count), chunked);
        }
        CHECK(chunked == whole);
    }
}

}  // namespace ultra::dsp
