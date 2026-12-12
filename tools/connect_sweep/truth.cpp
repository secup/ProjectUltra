#include "connect_sweep/truth.hpp"

#include <algorithm>
#include <cmath>

#include "sync/chirp.hpp"

namespace ultra::sweep {

namespace {

constexpr double kNoiseCfoBoundHz = 0.3;  // every chirp at -12 dB (docs/design/sync.md)

double powerRatio(double db) {
    return std::pow(10.0, db / 10.0);
}

double decibels(double ratio) {
    return 10.0 * std::log10(ratio);
}

double sigmasOff(const TruthReading& reading) {
    return std::abs(powerRatio(reading.snr_error_db) - 1.0) / reading.snr_sigma;
}

}  // namespace

TruthBounds truthBounds(const std::optional<sim::FadingProfile>& fading) {
    TruthBounds bounds{.fading = fading.has_value(), .cfo_hz = kNoiseCfoBoundHz};
    if (fading) {
        const double phantom = fading->delay_s * sync::kWideChirp.sweepRateHzPerS() / 2.0;
        bounds.cfo_hz += phantom + fading->spread_hz;
    }
    return bounds;
}

bool snrWithin(const TruthReading& reading) {
    return validReading(reading) && sigmasOff(reading) <= kTruthSigmas;
}

bool validReading(const TruthReading& reading) {
    return std::isfinite(reading.snr_error_db) && std::isfinite(reading.cfo_error_hz) &&
           std::isfinite(reading.snr_sigma) && reading.snr_sigma > 0.0;
}

TruthSummary judgeTruth(std::span<const TruthReading> readings, const TruthBounds& bounds) {
    TruthSummary summary;
    summary.frames = static_cast<int>(readings.size());
    summary.invalid = static_cast<int>(std::ranges::count_if(
        readings, [](const TruthReading& reading) { return !validReading(reading); }));
    if (readings.empty() || summary.invalid > 0) return summary;
    double sum = 0.0;
    double sum_squares = 0.0;
    for (const TruthReading& reading : readings) {
        summary.snr_worst_sigmas = std::max(summary.snr_worst_sigmas, sigmasOff(reading));
        summary.cfo_worst_hz = std::max(summary.cfo_worst_hz, std::abs(reading.cfo_error_hz));
        const double ratio = powerRatio(reading.snr_error_db);
        sum += ratio;
        sum_squares += ratio * ratio;
    }
    const auto n = static_cast<double>(readings.size());
    const double mean = sum / n;
    const double variance =
        n > 1.0 ? std::max(0.0, (sum_squares - n * mean * mean) / (n - 1.0)) : 0.0;
    const double standard_error = std::sqrt(variance / n);
    summary.snr_mean_db = decibels(mean);
    summary.snr_mean_se_db = decibels(1.0 + standard_error / mean);
    summary.snr_judged = !bounds.fading || summary.frames >= kMinFadingFrames;
    const bool snr_ok = bounds.fading ? std::abs(mean - 1.0) <= kTruthSigmas * standard_error
                                      : summary.snr_worst_sigmas <= kTruthSigmas;
    summary.within = (!summary.snr_judged || snr_ok) && summary.cfo_worst_hz <= bounds.cfo_hz;
    return summary;
}

}  // namespace ultra::sweep
