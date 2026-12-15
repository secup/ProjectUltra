#include "sim/if_filter.hpp"

#include <algorithm>
#include <cmath>
#include <optional>
#include <span>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "dsp/band_filter.hpp"
#include "dsp/response_bound.hpp"
#include "sim/if_tilt.hpp"

namespace ultra::sim {

namespace {

dsp::BandFilterSpec specOf(const IfFilterConfig& config, double stopband_db) {
    return {.low_hz = config.low_hz,
            .high_hz = config.high_hz,
            .transition_hz = config.transition_hz,
            .stopband_db = stopband_db};
}

// The tilt's largest gain over the band filter's flat band (it is monotone): at an end.
double flatBandPeak(const IfFilterConfig& config) {
    const double half = config.transition_hz / 2.0;
    return std::max(ifTiltGain(config, config.low_hz + half),
                    ifTiltGain(config, config.high_hz - half));
}

// The band filter's rejection. Outside the fitted range the cascade is at most the band filter's
// stopband error times the tilt FIR's peak there, so the band filter rejects by that peak over the
// flat band's: then |H| stays e max T down. Never less than kIfStopbandDb, which is also its
// flatness.
double bandStopbandDb(const IfFilterConfig& config, double outside_peak) {
    return kIfStopbandDb + std::max(0.0, dbFromAmplitudeRatio(outside_peak / flatBandPeak(config)));
}

// The cascade: the band taps convolved with the tilt's, summed in double. Both are odd and
// symmetric, so the cascade is too, and its delay is the sum of theirs.
std::vector<dsp::Complex> cascade(std::span<const float> band, std::span<const float> tilt) {
    std::vector<double> sum(band.size() + tilt.size() - 1, 0.0);
    for (std::size_t i = 0; i < band.size(); ++i)
        for (std::size_t j = 0; j < tilt.size(); ++j)
            sum[i + j] += static_cast<double>(band[i]) * static_cast<double>(tilt[j]);
    std::vector<dsp::Complex> taps(sum.size());
    for (std::size_t n = 0; n < sum.size(); ++n)
        taps[n] = dsp::Complex(static_cast<float>(sum[n]), 0.0F);
    return taps;
}

}  // namespace

double ifFilterWorstError(std::span<const dsp::Complex> taps, const IfFilterConfig& config) {
    std::vector<float> real(taps.size());
    for (std::size_t n = 0; n < taps.size(); ++n)
        real[n] = taps[n].real();
    const double half = config.transition_hz / 2.0;
    // The grid refined to a tenth of the promise, as dsp::bandFilterWorstError's.
    const double tolerance = amplitudeRatioFromDb(-kIfStopbandDb) / 10.0;
    const dsp::ResponseBand flat = ifTiltBand(config, config.low_hz + half, config.high_hz - half);
    return std::max(dsp::worstDeviationBound(real, std::span(&flat, 1), tolerance),
                    peakOutsideFittedRange(real, config, tolerance) / flatBandPeak(config));
}

bool isValid(const IfFilterConfig& config) {
    return dsp::isValid(specOf(config, kIfStopbandDb)) && std::isfinite(config.tilt_db) &&
           std::abs(config.tilt_db) <= kMaxIfTiltDb;
}

std::optional<IfFilter> IfFilter::design(const IfFilterConfig& config) {
    const std::optional<IfTilt> tilt = designIfTilt(config);
    if (!tilt) return std::nullopt;
    const std::optional<std::vector<float>> band =
        dsp::designBandFilter(specOf(config, bandStopbandDb(config, tilt->outside_peak)));
    if (!band) return std::nullopt;
    return IfFilter(config, cascade(*band, tilt->taps));
}

}  // namespace ultra::sim
