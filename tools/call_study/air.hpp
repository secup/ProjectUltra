#pragma once

// The short-call study's air: the dual chirp then the signature through v2's simulated path and
// receiver at the gate's SNR (peak over the noise in 3 kHz), every sample through tx's robust
// peak control, with a 2 s idle lead from which the callee measures its noise floor, as a
// listening station does. Adapted from the bottom-rung study's transmit().

#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "signature.hpp"
#include "sim/if_filter.hpp"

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
    BinNoiseSums noise;  // measured over the idle lead, at each trial bin
};

// The receiving radio's IF filter (sim::Receiver's), or none: the audio as it arrives.
using IfChoice = std::optional<ultra::sim::IfFilter>;

Heard transmit(std::span<const float> signature, double snr_db, ChannelKind channel, bool real_sync,
               std::uint64_t seed, const IfChoice& if_filter);

struct NoiseRecord {
    std::vector<std::complex<float>> analytic;
    std::size_t first = 0;  // the first candidate, after the noise-floor lead
    BinNoiseSums noise;
};
NoiseRecord noiseOnly(double seconds, std::uint64_t seed, const IfChoice& if_filter);
// The receiver's noise from a long record of its own (300 s, a seed of its own): the known-mean
// branch, its flat mean's estimation error about 0.4 % (per tone, 2 %).
BinNoiseSums knownNoise(const IfChoice& if_filter);

// Why a receive chain cannot run, if it cannot: it settles after the lead's first sample (its
// filters' overlap-save lengths, in series), or it remembers past the guard between the lead's
// last segment and the null's first candidate (its taps less one, in series).
std::optional<std::string> chainRefusal(const IfChoice& if_filter);

}  // namespace cs
