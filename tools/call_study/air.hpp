#pragma once

// The short-call study's air: the dual chirp then the signature through v2's simulated path and
// receiver at the gate's SNR (peak over the noise in 3 kHz), every sample through tx's robust
// peak control, with a 2 s idle lead from which the callee measures its noise floor, as a
// listening station does. Adapted from the bottom-rung study's transmit().

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

namespace cs {

enum class ChannelKind { Awgn, Good, Moderate, Poor };
ChannelKind parseChannel(const std::string& s);
// The second ray's delay (AWGN: Good's, for the worst-pair search only).
double rayDelayS(ChannelKind channel);

struct Heard {
    std::vector<std::complex<float>> analytic;
    std::size_t first = 0;      // the signature's first sample (genie or chirp)
    double timing_error = 0.0;  // first minus the true first, samples (genie: rounding only)
    double cfo_hz = 0.0;        // genie or chirp
    bool chirp_found = true;
    double noise_bin = 1.0;  // measured over the idle lead
    int noise_bins = 0;      // how many bin energies that mean averaged
};

Heard transmit(std::span<const float> signature, double snr_db, ChannelKind channel, bool real_sync,
               std::uint64_t seed);

struct NoiseRecord {
    std::vector<std::complex<float>> analytic;
    std::size_t first = 0;  // the first candidate, after the noise-floor lead
    double noise_bin = 1.0;
    int noise_bins = 0;
};
NoiseRecord noiseOnly(double seconds, std::uint64_t seed);
// The receiver's noise mean bin energy from a long record of its own (300 s, a seed of its own):
// the known-mean branch, its estimation error about 0.4 %.
double knownNoiseBin();

}  // namespace cs
