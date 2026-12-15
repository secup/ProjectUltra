#include "sim/if_tilt.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <numbers>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "dsp/fft.hpp"
#include "dsp/kaiser.hpp"
#include "dsp/response_bound.hpp"

namespace ultra::sim {

namespace {

// The fitted range: the band filter's flat band and both skirts, wherever it is above its
// stopband.
struct FittedRange {
    double from_hz;
    double to_hz;
};

FittedRange fittedRange(const IfFilterConfig& config) {
    const double half = config.transition_hz / 2.0;
    return {.from_hz = config.low_hz - half, .to_hz = config.high_hz + half};
}

// The tilt's slope as a natural-log amplitude per Hz: tilt_db over the -6 dB edges' span.
double logSlopePerHz(const IfFilterConfig& config) {
    return config.tilt_db / (config.high_hz - config.low_hz) * std::numbers::ln10 / 20.0;
}

// x - x^2 / (2 width) on [0, width], 0 below and width / 2 above: a slope of 1 at 0 easing to 0 at
// width.
double eased(double x, double width) {
    const double y = std::clamp(x, 0.0, width);
    return y - y * y / (2.0 * width);
}

// The target fitted over the whole band. Inside the fitted range it is T. Outside, the band filter
// is already in its stopband, so only the completion's height matters (the band filter's
// rejection pays it, if_filter.cpp). There the slope eases to flat over one transition width, or
// by 0 Hz or fs / 2 if nearer, where an even, periodic response is flat. The target and its slope
// are continuous, so its Fourier terms fall as 1 / j^3; a held, kinked completion's fall as
// 1 / j^2 and took 1.8-4.8 times the taps (measured at a 0.05 dB budget).
double completedGain(const IfFilterConfig& config, double f) {
    const FittedRange range = fittedRange(config);
    const double width = config.transition_hz;
    const double above = eased(f - range.to_hz, std::min(width, kSampleRateHz / 2.0 - range.to_hz));
    const double below = eased(range.from_hz - f, std::min(width, range.from_hz));
    return ifTiltGain(config, std::clamp(f, range.from_hz, range.to_hz)) *
           std::exp(logSlopePerHz(config) * (above - below));
}

// The least-squares fit to the completed target on `points` uniform points over one period (0 to
// fs). The cosines are orthogonal there, so term j is the target's DFT term j over points, and a
// longer FIR only adds terms.
std::vector<double> fitTerms(const IfFilterConfig& config, std::size_t points) {
    std::vector<dsp::Complex> samples(points);
    for (std::size_t k = 0; k < points; ++k) {
        const double f = kSampleRateHz * static_cast<double>(std::min(k, points - k)) /
                         static_cast<double>(points);
        samples[k] = dsp::Complex(static_cast<float>(completedGain(config, f)), 0.0F);
    }
    dsp::Fft(points).forward(samples);
    std::vector<double> terms(points / 2 + 1);
    for (std::size_t j = 0; j < terms.size(); ++j)
        terms[j] = static_cast<double>(samples[j].real()) / static_cast<double>(points);
    return terms;
}

std::vector<float> symmetricTaps(std::span<const double> terms, std::size_t half) {
    std::vector<float> taps(2 * half + 1);
    for (std::size_t j = 0; j <= half; ++j) {
        taps[half + j] = static_cast<float>(terms[j]);
        taps[half - j] = taps[half + j];
    }
    return taps;
}

// The longest tilt FIR: the band filter's Kaiser estimate at the config's transition.
std::size_t longestTilt(const IfFilterConfig& config) {
    return static_cast<std::size_t>(
        std::ceil(dsp::kaiserLengthEstimate(kIfStopbandDb, config.transition_hz / kSampleRateHz)));
}

// The relative error over the fitted range.
double fitError(std::span<const float> taps, const IfFilterConfig& config, double tolerance) {
    const FittedRange range = fittedRange(config);
    const dsp::ResponseBand band = ifTiltBand(config, range.from_hz, range.to_hz);
    return dsp::worstDeviationBound(taps, std::span(&band, 1), tolerance);
}

}  // namespace

double ifTiltGain(const IfFilterConfig& config, double f_hz) {
    const double middle_hz = (config.low_hz + config.high_hz) / 2.0;
    return amplitudeRatioFromDb(config.tilt_db * (f_hz - middle_hz) /
                                (config.high_hz - config.low_hz));
}

dsp::ResponseBand ifTiltBand(const IfFilterConfig& config, double from_hz, double to_hz) {
    return {.from_hz = from_hz,
            .to_hz = to_hz,
            .gain = ifTiltGain(config, from_hz),
            .log_slope_per_hz = logSlopePerHz(config),
            .relative = true};
}

double peakOutsideFittedRange(std::span<const float> taps, const IfFilterConfig& config,
                              double tolerance) {
    const FittedRange range = fittedRange(config);
    const dsp::ResponseBand bands[] = {{.from_hz = 0.0,
                                        .to_hz = range.from_hz,
                                        .gain = 0.0,
                                        .log_slope_per_hz = 0.0,
                                        .relative = false},
                                       {.from_hz = range.to_hz,
                                        .to_hz = kSampleRateHz / 2.0,
                                        .gain = 0.0,
                                        .log_slope_per_hz = 0.0,
                                        .relative = false}};
    return dsp::worstDeviationBound(taps, bands, tolerance);
}

// Lengths are tried from one tap up, each checked over the continuum, so the first that keeps the
// budget is the shortest. The fit's grid holds 8 points per tap of the longest, as the bound's
// grid does. The bound's grid is refined until its margin is a tenth of the budget at the fitted
// range's lowest gain, as the band filter's check refines to a tenth of its promise.
std::optional<IfTilt> designIfTilt(const IfFilterConfig& config) {
    if (!isValid(config)) return std::nullopt;
    const std::size_t longest = longestTilt(config);
    std::size_t points = 1;
    while (points < 8 * longest)
        points *= 2;
    const std::vector<double> terms = fitTerms(config, points);
    const double budget = amplitudeRatioFromDb(-kIfStopbandDb);
    const FittedRange range = fittedRange(config);
    const double tolerance =
        budget / 10.0 *
        std::min(ifTiltGain(config, range.from_hz), ifTiltGain(config, range.to_hz));
    for (std::size_t half = 0; 2 * half + 1 <= longest; ++half) {
        std::vector<float> taps = symmetricTaps(terms, half);
        const double error = fitError(taps, config, tolerance);
        if (error > budget) continue;
        const double peak = peakOutsideFittedRange(taps, config, tolerance);
        return IfTilt{.taps = std::move(taps), .worst_error = error, .outside_peak = peak};
    }
    return std::nullopt;
}

}  // namespace ultra::sim
