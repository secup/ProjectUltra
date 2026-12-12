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

}  // namespace ultra::sim
