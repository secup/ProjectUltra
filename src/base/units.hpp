#pragma once

// Physical units every module shares. A quantity carries its unit in its name (_hz, _db,
// _samples, _s); these functions are the only conversions between scales.

#include <cmath>

namespace ultra {

// The sound card rate every module runs at: one rate end to end, no resampling inside the modem.
inline constexpr double kSampleRateHz = 48000.0;

// The noise bandwidth of the channel SNR scale: SNR is the transmitter's peak envelope power over
// the noise power in this bandwidth, on every estimator, display and decision (SPEC, One SNR
// scale).
inline constexpr double kSnrNoiseBandwidthHz = 3000.0;

// Decibels of a power ratio, and back.
inline double dbFromPowerRatio(double ratio) {
    return 10.0 * std::log10(ratio);
}
inline double powerRatioFromDb(double db) {
    return std::pow(10.0, db / 10.0);
}

// Decibels of an amplitude ratio, and back.
inline double dbFromAmplitudeRatio(double ratio) {
    return 20.0 * std::log10(ratio);
}
inline double amplitudeRatioFromDb(double db) {
    return std::pow(10.0, db / 20.0);
}

}  // namespace ultra
