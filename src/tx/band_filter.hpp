#pragma once

// tx's in-band filter (SPEC: modulate, in-band filter, peak control, level): a linear-phase band
// filter over a whole key-down, so nothing a frame's joins put outside its band reaches the air.
// dsp's band filter (dsp/band_filter.hpp), stated by what the key-down carries: flat within
// 10^(-kBandStopbandDb / 20) over [flat_low_hz, flat_high_hz], that far down beyond a transition
// outside it, -6 dB half a transition out.

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"

namespace ultra::tx {

struct BandFilter {
    double flat_low_hz;
    double flat_high_hz;
    double transition_hz;
};

inline constexpr double kBandStopbandDb = 60.0;
inline constexpr double kOfdmBandTransitionHz = 100.0;

// An OFDM key-down's band: what it carries, its chirp's sweep and its frame's (the first and last
// carriers' centres widened by half a spacing; phy's bins 3..61 wideband, 54..74 at 500 Hz):
// 117.1875 to 2882.8125 Hz wideband (the carriers), 1250 to 1750 Hz at 500 Hz (the sweep; the
// carriers span 1253.9 to 1746.1). Not the chirp's ramps' spread beyond
// its ends: that passes the 500 Hz frame's sidelobes into its neighbours (tx.md).
BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp,
                    double transition_hz = kOfdmBandTransitionHz);

// The filter's taps: odd length, symmetric, grown until the measured response keeps the promise;
// nothing when dsp's designer refuses the band (dsp::isValid: e.g. a transition reaching 0 Hz).
std::optional<std::vector<float>> bandFilterTaps(const BandFilter& filter);

// The worst deviation of the taps' response from the promise: |H| - 1 in the flat band, |H| in
// the stopbands.
double bandFilterWorstError(std::span<const float> taps, const BandFilter& filter);

// The audio through the taps, the filter's delay taken out (no taps: the audio as it is, lead 0):
// `lead` samples of the filter's precursor before the input's first sample, then the input's span,
// then as many of tail.
struct BandFiltered {
    std::vector<float> samples;
    std::size_t lead;
};

BandFiltered filterBand(std::span<const float> audio, std::span<const float> taps);

}  // namespace ultra::tx
