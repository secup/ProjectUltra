#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/dial_profile.hpp"
#include "sim/path.hpp"
#include "sim/piecewise.hpp"
#include "sim/random.hpp"

namespace ultra::sim {

namespace {

constexpr double kToneHz = 1000.0;

// A dial that holds 1 s, steps 4 Hz up (1 ms), holds to 2 s, then drifts 2 Hz/s to 3 s.
DialProfile stepThenRamp() {
    return DialProfile({{.t_s = 1.0, .hz = 0.0},
                        {.t_s = 1.001, .hz = 4.0},
                        {.t_s = 2.0, .hz = 4.0},
                        {.t_s = 3.0, .hz = 6.0}});
}

// A tone through two paths alike, one fed the tone and one the tone times j: the path is linear
// and its output Re{g e^(j phi) x}, so the two give the output's analytic signal, Re and -Im.
std::vector<std::complex<double>> analyticOutput(const PathConfig& config, double seconds) {
    Path real_path(config, Random(5));
    Path imaginary_path(config, Random(5));
    const auto length = static_cast<std::size_t>(seconds * kSampleRateHz);
    std::vector<std::complex<double>> output(length);
    for (std::size_t n = 0; n < length; ++n) {
        const std::complex<double> x = std::polar(
            1.0, 2.0 * std::numbers::pi * kToneHz * static_cast<double>(n) / kSampleRateHz);
        const double re = real_path.step(x);
        const double im = -imaginary_path.step(std::complex<double>(0.0, 1.0) * x);
        output[n] = {re, im};
    }
    return output;
}

// The offset the path applied between samples n and n + 1, measured from its output.
double measuredOffsetHz(std::span<const std::complex<double>> output, std::size_t n) {
    return std::arg(output[n + 1] * std::conj(output[n])) * kSampleRateHz /
               (2.0 * std::numbers::pi) -
           kToneHz;
}

}  // namespace

ULTRA_TEST(aDialProfileIsLinearInHzAndHeldAtItsEnds) {
    const DialProfile still;
    CHECK(still.constant());
    CHECK(still.hzAt(42.0) == 0.0);
    const DialProfile profile = stepThenRamp();
    CHECK(!profile.constant());
    CHECK(profile.hzAt(0.0) == 0.0 && profile.hzAt(1.0) == 0.0);
    CHECK_NEAR(profile.hzAt(1.0005), 2.0, 1e-9);
    CHECK_NEAR(profile.hzAt(1.5), 4.0, 0.0);
    CHECK_NEAR(profile.hzAt(2.5), 5.0, 1e-12);
    CHECK(profile.hzAt(1e6) == 6.0);
    // A step is a 1 ms relock from its time.
    const DialProfile step = dialStep(10.0, -4.0);
    CHECK(step.points().size() == 2 && step.hzAt(10.0) == 0.0);
    CHECK_NEAR(step.hzAt(10.0005), -2.0, 1e-9);
    CHECK(step.hzAt(10.001) == -4.0 && step.hzAt(500.0) == -4.0);
}

ULTRA_TEST(aProfileRefusesTimesOutOfOrderAndValuesNotFinite) {
    const auto valid = [](std::vector<DialPoint> points) {
        return piecewiseValid<DialPoint, &DialPoint::hz>(points);
    };
    CHECK(valid({}) && valid({{.t_s = 0.0, .hz = 1.0}, {.t_s = 0.001, .hz = 2.0}}));
    CHECK(!valid({{.t_s = 1.0, .hz = 0.0}, {.t_s = 1.0, .hz = 4.0}}));
    CHECK(!valid({{.t_s = 2.0, .hz = 0.0}, {.t_s = 1.0, .hz = 4.0}}));
    CHECK(!valid({{.t_s = std::numeric_limits<double>::quiet_NaN(), .hz = 0.0}}));
    CHECK(!valid({{.t_s = 0.0, .hz = std::numeric_limits<double>::infinity()}}));
}

// A receiver hears a sender's dial change less its own, at every time: the difference is exact
// on the union of the two profiles' times.
ULTRA_TEST(aPairHearsTheSendersChangeLessTheReceivers) {
    const DialProfile sender = stepThenRamp();
    const DialProfile receiver({{.t_s = 0.0, .hz = 0.0}, {.t_s = 2.5, .hz = 1.0}});
    const DialProfile heard = heardChange(sender, receiver);
    CHECK(heard.points().size() == 6);
    for (int step = -10000; step < 40000; ++step) {  // every 0.1 ms from -1 s to 4 s
        const double t_s = 1e-4 * step;
        CHECK_NEAR(heard.hzAt(t_s), sender.hzAt(t_s) - receiver.hzAt(t_s), 1e-9);
    }
    CHECK(heardChange({}, {}).constant());
    CHECK_NEAR(heardChange({}, receiver).hzAt(2.5), -1.0, 0.0);
}

// What the audio carries: between any two samples the tone moved by the dial offset in force, the
// offset plus the change at the path's last 1 ms step, through the step and along the ramp; the
// phase never jumps (a jump would show as a wrong frequency at one sample).
ULTRA_TEST(aToneFollowsTheDialSampleBySample) {
    const PathConfig config{
        .gain = 1.0, .fading = std::nullopt, .dial_offset_hz = 7.3, .dial_change = stepThenRamp()};
    const auto output = analyticOutput(config, 3.5);
    double worst = 0.0;
    for (std::size_t n = 0; n + 1 < output.size(); ++n) {
        const std::size_t step = n - n % Path::kLevelStepSamples;
        const double truth =
            7.3 + config.dial_change.hzAt(static_cast<double>(step) / kSampleRateHz);
        worst = std::max(worst, std::abs(measuredOffsetHz(output, n) - truth));
    }
    // Float output: a phase difference to ~1e-7 rad, 1e-3 Hz at 48 kHz.
    CHECK(worst < 0.005);
    Path path(config, Random(5));
    std::vector<float> ignored(static_cast<std::size_t>(2.5 * kSampleRateHz));
    path.process(std::vector<std::complex<double>>(ignored.size()), ignored);
    CHECK_NEAR(path.dialOffsetHz(), 7.3 + config.dial_change.hzAt(2.5 - 48.0 / kSampleRateHz),
               1e-12);
}

// A path without a dial change applies dial_offset_hz unchanged; with one, any split of the
// stream gives the same output.
ULTRA_TEST(aDialChangeIgnoresChunking) {
    const PathConfig config{.level = {},
                            .fading = kItuModerate,
                            .dial_offset_hz = -3.5,
                            .dial_change = dialStep(0.25, 4.0)};
    std::vector<std::complex<double>> input(30000);
    for (std::size_t n = 0; n < input.size(); ++n)
        input[n] = std::polar(
            1.0, 2.0 * std::numbers::pi * 777.0 * static_cast<double>(n) / kSampleRateHz);
    Path whole_path(config, Random(21));
    std::vector<float> whole(input.size());
    whole_path.process(input, whole);
    for (const std::size_t chunk : {1U, 47U, 333U}) {
        Path path(config, Random(21));
        std::vector<float> chunked(input.size());
        for (std::size_t start = 0; start < input.size(); start += chunk) {
            const std::size_t count = std::min(chunk, input.size() - start);
            path.process(std::span(input).subspan(start, count),
                         std::span(chunked).subspan(start, count));
        }
        CHECK(chunked == whole);
    }
    Path still(PathConfig{.fading = kItuModerate, .dial_offset_hz = -3.5}, Random(21));
    std::vector<float> held(input.size());
    still.process(input, held);
    // Equal before the step, apart after it.
    const auto step = static_cast<std::size_t>(0.25 * kSampleRateHz);
    CHECK(
        std::equal(held.begin(), held.begin() + static_cast<std::ptrdiff_t>(step), whole.begin()));
    CHECK(!std::equal(held.begin(), held.end(), whole.begin()));
}

}  // namespace ultra::sim
