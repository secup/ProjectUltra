#pragma once

// tx's in-band filter (SPEC: modulate, in-band filter, peak control, level): a linear-phase band
// filter over a whole key-down, so nothing a frame's joins put outside its band reaches the air.
// dsp's band filter (dsp/band_filter.hpp), stated by what the key-down carries: flat within
// 10^(-kBandStopbandDb / 20) over [flat_low_hz, flat_high_hz], that far down beyond a transition
// outside it, -6 dB half a transition out.

#include <array>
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

// The emission mask (SPEC, Channels): each neighbour channel, as wide as the channel and 50 Hz
// beyond its edge, kMaskDbc under the key-down's whole power.
inline constexpr double kMaskDbc = -40.0;

// An audio span's worse neighbour channel over its whole power, dB (SPEC, Channels: 2.8 kHz and
// 500 Hz, centred at 1500 Hz). Each neighbour is as wide as the channel, 50 Hz (a neighbour's IF
// skirt) beyond its edge: at 500 Hz [700, 1200] and [1800, 2300] Hz. Fixed by SPEC, never by the
// TX filter's band (Codex on 571427c3).
double adjacentChannelDbc(std::span<const float> audio, const phy::OfdmGeometry& geometry);

// The powers adjacentChannelDbc reads (FFT bin powers, one-sided): each neighbour's and the whole
// span's. Spans of one length add, so an ensemble's power-averaged ACPR is the sums' ratio
// (adjacentChannelDbc of the sums), as an analyzer averaging over the transmission reads it.
struct AdjacentPowers {
    double below = 0.0;
    double above = 0.0;
    double all = 0.0;
    AdjacentPowers& operator+=(const AdjacentPowers& other) {
        below += other.below;
        above += other.above;
        all += other.all;
        return *this;
    }
};
AdjacentPowers adjacentChannelPowers(std::span<const float> audio,
                                     const phy::OfdmGeometry& geometry);
double adjacentChannelDbc(const AdjacentPowers& powers);

// An OFDM band's transition, per geometry (it sets the filter's support: a key-down's lead and
// tail, so burst timing and the ACK window, which must not depend on the rung): one of
// kOfdmBandTransitionsHz, chosen with the clip rule (clip_rule.hpp, ofdmBandChoice). A (T, C, L)
// is a candidate only while its frame alone (no chirp in the denominator: a warm burst carries
// none), limited as it goes on the air, keeps its neighbours kMaskMarginDb under the mask; the
// in-band cost of each T (the filter's ISI across the CP) is in the rule's distortion. The
// narrower the transition, the longer the filter (group delay 1 / transition: at 50 Hz 3607 taps,
// 37.6 ms wideband, 3537 and 36.8 ms at 500 Hz). At 100 Hz the neighbour's first stretch (wideband
// 2950-2982.8 Hz, 500 Hz 1800-1850) lies inside the transition, where anything in band, the final
// limit's products included, leaks at the transition's gain.
inline constexpr std::array<double, 3> kOfdmBandTransitionsHz{100.0, 50.0, 25.0};
inline constexpr double kMaskMarginDb = 10.0;
// Whether neighbours at `mask_dbc` keep that margin.
constexpr bool keepsMaskMargin(double mask_dbc) {
    return mask_dbc <= kMaskDbc - kMaskMarginDb;
}
double ofdmBandTransitionHz(const phy::OfdmGeometry& geometry);

// An OFDM key-down's band: what it carries, its chirp's sweep and its frame's (the first and last
// carriers' centres widened by half a spacing; phy's bins 3..61 wideband, 54..74 at 500 Hz):
// 117.1875 to 2882.8125 Hz wideband (the carriers), 1250 to 1750 Hz at 500 Hz (the sweep; the
// carriers span 1253.9 to 1746.1). Not the chirp's ramps' spread beyond
// its ends: that passes the 500 Hz frame's sidelobes into its neighbours (tx.md).
// At the geometry's transition (ofdmBandTransitionHz), or at `transition_hz`.
BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp);
BandFilter ofdmBand(const phy::OfdmGeometry& geometry, const sync::ChirpGeometry& chirp,
                    double transition_hz);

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
