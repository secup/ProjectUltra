#include "sim/noise.hpp"

#include <cmath>

#include "base/units.hpp"

namespace ultra::sim {

double noisePowerInBand(double sigma, double bandwidth_hz) {
    return sigma * sigma * bandwidth_hz / (kSampleRateHz / 2.0);
}

double noiseSigmaForSnr(double snr_db, double pep_amplitude) {
    const double pep = pep_amplitude * pep_amplitude / 2.0;
    const double noise_in_band = pep / powerRatioFromDb(snr_db);
    return std::sqrt(noise_in_band * (kSampleRateHz / 2.0) / kSnrNoiseBandwidthHz);
}

double pathGainForSnr(double snr_db, double pep_amplitude, double noise_sigma) {
    // The floor's sigma is linear in the transmitter's amplitude, so the gain is their ratio.
    return noise_sigma / noiseSigmaForSnr(snr_db, pep_amplitude);
}

}  // namespace ultra::sim
