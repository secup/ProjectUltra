#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/level_profile.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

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

// The output's amplitude at an integer-Hz frequency over the second starting at `start`.
double amplitude(const std::vector<float>& output, double frequency_hz, std::size_t start) {
    const auto measured = static_cast<std::size_t>(kSampleRateHz);
    std::complex<double> sum = 0.0;
    for (std::size_t n = start; n < start + measured; ++n) {
        const double phase =
            2.0 * std::numbers::pi * frequency_hz * static_cast<double>(n) / kSampleRateHz;
        sum += static_cast<double>(output[n]) * std::polar(1.0, -phase);
    }
    return 2.0 * std::abs(sum) / static_cast<double>(measured);
}

std::size_t seconds(double s) {
    return static_cast<std::size_t>(s * kSampleRateHz);
}

}  // namespace

ULTRA_TEST(aLevelProfileIsLinearInDbAndHeldAtItsEnds) {
    const LevelProfile constant;
    CHECK(constant.constant());
    CHECK_NEAR(constant.dbAt(123.0), 0.0, 0.0);
    const LevelProfile profile(
        {{.t_s = 10.0, .db = 0.0}, {.t_s = 20.0, .db = -6.0}, {.t_s = 30.0, .db = 4.0}});
    CHECK_NEAR(profile.dbAt(0.0), 0.0, 0.0);
    CHECK_NEAR(profile.dbAt(15.0), -3.0, 1e-12);
    CHECK_NEAR(profile.dbAt(20.0), -6.0, 1e-12);
    CHECK_NEAR(profile.dbAt(27.5), 1.5, 1e-12);
    CHECK_NEAR(profile.dbAt(1e6), 4.0, 0.0);
}

ULTRA_TEST(aPathFollowsItsLevel) {
    // Held at 0 dB for 1 s, then 6 dB down from 2 s: the tone leaves at the path's gain, then at
    // the gain 6 dB down; frequencyResponse reports the level in force.
    const LevelProfile profile({{.t_s = 1.0, .db = 0.0}, {.t_s = 2.0, .db = -6.0}});
    Path path({.gain = 0.5, .level = profile, .fading = std::nullopt}, Random(1));
    const std::vector<std::complex<double>> input = analyticTone(1000.0, seconds(4.0));
    std::vector<float> output(input.size());
    path.process(input, output);
    const double down = std::pow(10.0, -6.0 / 20.0);
    CHECK_NEAR(amplitude(output, 1000.0, 0), 0.5, kFloatProjection);
    CHECK_NEAR(amplitude(output, 1000.0, seconds(3.0)), 0.5 * down, kFloatProjection);
    CHECK_NEAR(path.levelDb(), -6.0, 1e-12);
    CHECK_NEAR(std::abs(path.frequencyResponse(1000.0)), 0.5 * down, 1e-12);
}

ULTRA_TEST(aLevelIgnoresChunking) {
    const LevelProfile profile({{.t_s = 0.0, .db = 0.0}, {.t_s = 0.5, .db = -10.0}});
    const std::vector<std::complex<double>> input = analyticTone(777.0, 30000);
    Path whole_path({.level = profile, .fading = kItuModerate, .dial_offset_hz = 3.5}, Random(21));
    std::vector<float> whole(input.size());
    whole_path.process(input, whole);
    for (const std::size_t chunk : {1U, 47U, 333U}) {
        Path path({.level = profile, .fading = kItuModerate, .dial_offset_hz = 3.5}, Random(21));
        std::vector<float> chunked(input.size());
        for (std::size_t start = 0; start < input.size(); start += chunk) {
            const std::size_t count = std::min(chunk, input.size() - start);
            path.process(std::span(input).subspan(start, count),
                         std::span(chunked).subspan(start, count));
        }
        CHECK(chunked == whole);
    }
}

ULTRA_TEST(aSlowFadeIsItsGaussMarkovProcess) {
    // sigma 6 dB, tau 30 s, sampled every 1 s for 10^5 s. Successive samples are correlated
    // (a = e^(-1/30)), so the estimates' standard errors use N_eff = N (1 - a) / (1 + a) ~ 1680:
    // mean sigma / sqrt(N_eff) = 0.15 dB, standard deviation sigma / sqrt(2 N_eff) = 0.10 dB, the
    // lag-tau correlation about sqrt((1 + e^-2) / N_eff) ~ 0.026. Bounds at four of each.
    constexpr double kSigma = 6.0;
    constexpr double kTau = 30.0;
    const LevelProfile profile = slowFade(Random(52001), kSigma, kTau, 1e5, 1.0);
    const std::vector<LevelPoint>& points = profile.points();
    CHECK(points.size() == 100'001);
    const auto n = static_cast<double>(points.size());
    double sum = 0.0;
    double square = 0.0;
    for (const LevelPoint& point : points) {
        sum += point.db;
        square += point.db * point.db;
    }
    const double mean = sum / n;
    const double sd = std::sqrt(square / n - mean * mean);
    const double a = std::exp(-1.0 / kTau);
    const double effective = n * (1.0 - a) / (1.0 + a);
    CHECK_NEAR(mean, 0.0, 4.0 * kSigma / std::sqrt(effective));
    CHECK_NEAR(sd, kSigma, 4.0 * kSigma / std::sqrt(2.0 * effective));
    const auto lag = static_cast<std::size_t>(kTau);
    double product = 0.0;
    for (std::size_t k = lag; k < points.size(); ++k)
        product += (points[k].db - mean) * (points[k - lag].db - mean);
    const double correlation = product / (n - static_cast<double>(lag)) / (sd * sd);
    CHECK_NEAR(correlation, std::exp(-1.0), 4.0 * std::sqrt((1.0 + std::exp(-2.0)) / effective));
}

ULTRA_TEST(aSlowFadeIsItsSeedsAlone) {
    const LevelProfile one = slowFade(Random(7), 4.0, 20.0, 600.0, 0.5);
    const LevelProfile again = slowFade(Random(7), 4.0, 20.0, 600.0, 0.5);
    const LevelProfile other = slowFade(Random(8), 4.0, 20.0, 600.0, 0.5);
    CHECK(one.points().size() == 1201);
    bool same = true;
    bool differs = false;
    for (std::size_t k = 0; k < one.points().size(); ++k) {
        same = same && one.points()[k].db == again.points()[k].db;
        differs = differs || one.points()[k].db != other.points()[k].db;
    }
    CHECK(same);
    CHECK(differs);
}

}  // namespace ultra::sim
