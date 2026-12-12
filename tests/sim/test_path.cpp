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

// The analytic filter's ripple (60 dB design): a tone's response is within this of exact.
constexpr double kAnalyticRipple = 1e-3;

std::vector<float> tone(double frequency_hz, std::size_t length) {
    std::vector<float> samples(length);
    for (std::size_t n = 0; n < length; ++n) {
        samples[n] = static_cast<float>(std::cos(2.0 * std::numbers::pi * frequency_hz *
                                                 static_cast<double>(n) / kSampleRateHz));
    }
    return samples;
}

// The output's complex amplitude at frequency_hz, referred to the input's time (n - latency),
// over one second from `start`: an integer number of cycles of every integer-Hz tone, so
// other tones and images project to zero.
std::complex<double> projection(const std::vector<float>& output, double frequency_hz,
                                std::size_t start, std::size_t latency) {
    const auto measured = static_cast<std::size_t>(kSampleRateHz);
    std::complex<double> sum = 0.0;
    for (std::size_t n = start; n < start + measured; ++n) {
        const double phase = 2.0 * std::numbers::pi * frequency_hz *
                             (static_cast<double>(n) - static_cast<double>(latency)) /
                             kSampleRateHz;
        sum += static_cast<double>(output[n]) * std::polar(1.0, -phase);
    }
    return sum / static_cast<double>(measured);
}

std::vector<float> run(Path& path, const std::vector<float>& input) {
    std::vector<float> output(input.size());
    path.process(input, output);
    return output;
}

}  // namespace

ULTRA_TEST(awgnPathIsGainAndDelay) {
    Path path({.gain = 0.7, .fading = std::nullopt}, Random(1));
    const std::vector<float> input = tone(1234.0, 20000);
    const std::vector<float> output = run(path, input);
    const std::size_t latency = path.latencySamples();
    for (std::size_t n = latency; n < input.size(); ++n) {
        CHECK_NEAR(output[n], 0.7 * input[n - latency], 1e-4);
    }
}

ULTRA_TEST(everyPathHasTheSameLatency) {
    const Path awgn({}, Random(1));
    const Path poor({.fading = kItuPoor}, Random(1));
    CHECK(awgn.latencySamples() == poor.latencySamples());
}

ULTRA_TEST(staticTwoPathMatchesItsResponse) {
    // Both paths take the same analytic filter, so a tone leaves at A(f) H(f) with
    // |A(f) - 1| <= the ripple.
    for (const double frequency_hz : {300.0, 1500.0, 2700.0}) {
        Path path({.gain = 0.5, .fading = FadingProfile{.delay_s = 0.002, .spread_hz = 0.0}},
                  Random(17));
        const std::size_t latency = path.latencySamples();
        const std::vector<float> output = run(path, tone(frequency_hz, 3 * latency + 48000));
        const std::complex<double> response = path.frequencyResponse(frequency_hz);
        const std::complex<double> measured =
            2.0 * projection(output, frequency_hz, 3 * latency, latency);
        CHECK_NEAR(std::abs(measured - response), 0.0, kAnalyticRipple * std::abs(response) + 1e-5);
    }
}

ULTRA_TEST(twoPathMeanPowerIsTheGainSquared) {
    // |H|^2 of two equal-power Rayleigh paths is exponential with mean gain^2: standard error
    // gain^2 / sqrt(seeds).
    constexpr int kSeeds = 400;
    double power = 0.0;
    for (int seed = 0; seed < kSeeds; ++seed) {
        const Path path({.gain = 0.5, .fading = FadingProfile{.delay_s = 0.002, .spread_hz = 0.0}},
                        Random(static_cast<std::uint64_t>(seed)));
        power += std::norm(path.frequencyResponse(1000.0));
    }
    CHECK_NEAR(power / kSeeds, 0.25, 4.0 * 0.25 / std::sqrt(static_cast<double>(kSeeds)));
}

ULTRA_TEST(dialOffsetMovesTheTone) {
    Path path({.gain = 0.8, .fading = std::nullopt, .dial_offset_hz = 10.0}, Random(1));
    const std::size_t latency = path.latencySamples();
    const std::vector<float> output = run(path, tone(1000.0, 2 * latency + 48000));
    const double moved = 2.0 * std::abs(projection(output, 1010.0, 2 * latency, latency));
    const double left = 2.0 * std::abs(projection(output, 1000.0, 2 * latency, latency));
    CHECK_NEAR(moved, 0.8, kAnalyticRipple * 0.8);
    CHECK(left < kAnalyticRipple * 0.8);
}

ULTRA_TEST(pathIgnoresChunking) {
    const std::vector<float> input = tone(777.0, 30000);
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
