#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <span>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/response_bound.hpp"

namespace ultra::dsp {

namespace {

// The odd symmetric taps of H(f) = centre + sum_j 2 h_j cos(2 pi j f / fs), j = 1 .. size.
std::vector<float> symmetric(float centre, const std::vector<float>& outer) {
    std::vector<float> taps(2 * outer.size() + 1);
    taps[outer.size()] = centre;
    for (std::size_t j = 0; j < outer.size(); ++j) {
        taps[outer.size() + 1 + j] = outer[j];
        taps[outer.size() - 1 - j] = outer[j];
    }
    return taps;
}

// The worst relative deviation from the band's target, read every 0.01 Hz.
double denseWorst(std::span<const float> taps, const ResponseBand& band) {
    const std::size_t c = taps.size() / 2;
    double worst = 0.0;
    const auto steps = static_cast<std::size_t>((band.to_hz - band.from_hz) / 0.01);
    for (std::size_t step = 0; step <= steps; ++step) {
        const double f = band.from_hz + 0.01 * static_cast<double>(step);
        double h = taps[c];
        for (std::size_t j = 1; j <= c; ++j)
            h += 2.0 * static_cast<double>(taps[c + j]) *
                 std::cos(2.0 * std::numbers::pi * static_cast<double>(j) * f / kSampleRateHz);
        const double target = band.gain * std::exp(band.log_slope_per_hz * (f - band.from_hz));
        worst = std::max(worst, std::abs(h - target) / target);
    }
    return worst;
}

}  // namespace

// A ripple 1 + 0.01 cos(2 pi 5 f / fs) peaks at 9600 Hz. At a tolerance the first grid already
// meets (128 points, 375 Hz apart) the nearest grid points read 0.9952 and 0.9892 of the peak, so
// only the margin between grid points keeps the bound above it.
ULTRA_TEST(theBoundHoldsBetweenGridPoints) {
    const std::vector<float> taps = symmetric(1.0F, {0.0F, 0.0F, 0.0F, 0.0F, 0.005F});
    const ResponseBand flat{.from_hz = 8000.0,
                            .to_hz = 11000.0,
                            .gain = 1.0,
                            .log_slope_per_hz = 0.0,
                            .relative = true};
    CHECK(worstDeviationBound(taps, std::span(&flat, 1), 1e6) >=
          static_cast<double>(taps.back()) * 2.0);
}

// The same ripple on 2 against a target 2 e^(1e-6 (f - 8000)), read relative to the target. The
// grid points read at most the truth, so the bound exceeds it by at most the drift across one
// spacing and the margin over the target's smallest value; a second margin covers the float FFT's
// rounding (~1e-7) and the dense reading's spacing, both far inside it. Read as it is, the
// deviation would be twice as large.
ULTRA_TEST(aRelativeBandIsReadAgainstItsTarget) {
    constexpr float kRipple = 0.01F;
    constexpr double kSpacingHz = kSampleRateHz / 128.0;  // the first grid: 8 x 11 taps, rounded up
    const std::vector<float> taps = symmetric(2.0F, {0.0F, 0.0F, 0.0F, 0.0F, kRipple});
    const ResponseBand tilt{.from_hz = 8000.0,
                            .to_hz = 11000.0,
                            .gain = 2.0,
                            .log_slope_per_hz = 1e-6,
                            .relative = true};
    const double truth = denseWorst(taps, tilt);
    const double bound = worstDeviationBound(taps, std::span(&tilt, 1), 1e6);
    const double largest =
        tilt.gain * std::exp(tilt.log_slope_per_hz * (tilt.to_hz - tilt.from_hz));
    const double w = 2.0 * std::numbers::pi * 5.0 / kSampleRateHz;
    const double curvature = 2.0 * static_cast<double>(kRipple) * w * w +
                             tilt.log_slope_per_hz * tilt.log_slope_per_hz * largest;
    const double margin = curvature * kSpacingHz * kSpacingHz / 8.0 / tilt.gain;
    const double drift = std::exp(tilt.log_slope_per_hz * kSpacingHz);
    CHECK(bound >= truth);
    CHECK(bound <= truth * drift + 2.0 * margin);
}

}  // namespace ultra::dsp
