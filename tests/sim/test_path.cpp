#include <cmath>
#include <complex>
#include <numbers>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/path.hpp"

namespace ultra::sim {

namespace {

// Output samples are floats: a one-second projection of them is exact to about 1e-7.
constexpr double kFloatProjection = 1e-5;

std::vector<std::complex<double>> analyticTone(double frequency_hz, std::size_t length) {
    std::vector<std::complex<double>> samples(length);
    for (std::size_t n = 0; n < length; ++n) {
        samples[n] = std::polar(
            1.0, 2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kSampleRateHz);
    }
    return samples;
}

// The output's complex amplitude at frequency_hz over one second from `start`: an integer number
// of cycles of every integer-Hz tone, so other tones project to zero. Re{H e^(j w n)} gives H / 2.
std::complex<double> projection(const std::vector<float>& output, double frequency_hz,
                                std::size_t start) {
    const auto measured = static_cast<std::size_t>(kSampleRateHz);
    std::complex<double> sum = 0.0;
    for (std::size_t n = start; n < start + measured; ++n) {
        const double phase =
            2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kSampleRateHz;
        sum += static_cast<double>(output[n]) * std::polar(1.0, -phase);
    }
    return sum / static_cast<double>(measured);
}

std::vector<float> run(Path& path, const std::vector<std::complex<double>>& input) {
    std::vector<float> output(input.size());
    path.process(input, output);
    return output;
}

constexpr FadingProfile kStaticTwoPath{.delay_s = 0.002, .spread_hz = 0.0};

}  // namespace

ULTRA_TEST(awgnPathIsItsGain) {
    Path path({.gain = 0.7, .fading = std::nullopt}, Random(1));
    const std::vector<std::complex<double>> input = analyticTone(1234.0, 5000);
    const std::vector<float> output = run(path, input);
    for (std::size_t n = 0; n < input.size(); ++n) {
        CHECK_NEAR(output[n], 0.7 * input[n].real(), 1e-6);
    }
}

ULTRA_TEST(staticTwoPathMatchesItsResponse) {
    for (const double frequency_hz : {300.0, 1500.0, 2700.0}) {
        Path path({.gain = 0.5, .fading = kStaticTwoPath}, Random(17));
        const std::vector<float> output = run(path, analyticTone(frequency_hz, 49000));
        const std::complex<double> measured = 2.0 * projection(output, frequency_hz, 1000);
        CHECK_NEAR(std::abs(measured - path.frequencyResponse(frequency_hz)), 0.0,
                   kFloatProjection);
    }
}

ULTRA_TEST(twoPathMeanPowerIsTheGainSquared) {
    // |H|^2 of two equal-power Rayleigh paths is exponential with mean gain^2: standard error
    // gain^2 / sqrt(seeds).
    constexpr int kSeeds = 400;
    double power = 0.0;
    for (int seed = 0; seed < kSeeds; ++seed) {
        const Path path({.gain = 0.5, .fading = kStaticTwoPath},
                        Random(static_cast<std::uint64_t>(seed)));
        power += std::norm(path.frequencyResponse(1000.0));
    }
    CHECK_NEAR(power / kSeeds, 0.25, 4.0 * 0.25 / std::sqrt(static_cast<double>(kSeeds)));
}

ULTRA_TEST(dialOffsetMovesTheTone) {
    Path path({.gain = 0.8, .fading = std::nullopt, .dial_offset_hz = 10.0}, Random(1));
    const std::vector<float> output = run(path, analyticTone(1000.0, 48000));
    CHECK_NEAR(2.0 * std::abs(projection(output, 1010.0, 0)), 0.8, kFloatProjection);
    CHECK_NEAR(std::abs(projection(output, 1000.0, 0)), 0.0, kFloatProjection);
}

ULTRA_TEST(pathIgnoresChunking) {
    const std::vector<std::complex<double>> input = analyticTone(777.0, 30000);
    Path whole_path({.fading = kItuModerate, .dial_offset_hz = 3.5}, Random(21));
    const std::vector<float> whole = run(whole_path, input);
    for (const std::size_t chunk : {1u, 333u}) {
        Path path({.fading = kItuModerate, .dial_offset_hz = 3.5}, Random(21));
        std::vector<float> chunked(input.size());
        for (std::size_t start = 0; start < input.size(); start += chunk) {
            const std::size_t count = std::min(chunk, input.size() - start);
            path.process(std::span(input).subspan(start, count),
                         std::span(chunked).subspan(start, count));
        }
        CHECK(chunked == whole);
    }
}

}  // namespace ultra::sim
