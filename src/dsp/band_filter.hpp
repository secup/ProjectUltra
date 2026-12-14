#pragma once

// A linear-phase band filter, stated the way a radio states one: by its -6 dB edges. The response
// is flat within 10^(-stopband_db / 20) from low_hz + transition_hz / 2 to high_hz -
// transition_hz / 2, and that far down below low_hz - transition_hz / 2 and above high_hz +
// transition_hz / 2. The transmitter's band filter (tx/band_filter.hpp); the simulated receiver's
// IF filter (sim/if_filter.hpp) still has its own copy and moves onto this one next.
//
// Every filter is designed at kSampleRateHz (base/units.hpp), the rate the modem runs at: a
// filter designed at another rate puts its edges elsewhere (1250-1750 Hz designed at 96 kHz passes
// 625-875 Hz at 48 kHz), so the rate is no parameter.

#include <cstddef>
#include <optional>
#include <span>
#include <vector>

namespace ultra::dsp {

struct BandFilterSpec {
    double low_hz;         // -6 dB
    double high_hz;        // -6 dB
    double transition_hz;  // flat to stopband_db down
    double stopband_db;    // the stopbands' rejection, and the flat band's error
};

// The longest filter designed: the length grows to at most twice the Kaiser estimate, within
// this, so a skirt under ~5 Hz at 48 kHz (60 dB) is refused. The response check's grid is at
// least 8 times the taps (2^19 points at this length), refined to at most 2^22 points (32 MiB of
// spectrum): a design, done once per geometry and cached, never in the audio callback.
inline constexpr std::size_t kMaxBandFilterTaps = 65535;

// A filter the designer can try: finite edges; a positive rejection; the lower skirt above 0 Hz,
// the passband wider than one transition and the upper skirt below the Nyquist frequency; and a
// Kaiser estimate of at least three taps whose length limit stays within kMaxBandFilterTaps.
// Allocates nothing.
bool isValid(const BandFilterSpec& spec);

// Odd length, symmetric (real) Kaiser-windowed taps whose response keeps the promise over the whole
// continuum (bandFilterWorstError's bound): the first odd length from the Kaiser estimate up that
// does, with the window built for the promise or 1 or 2 dB more (not a proven global minimum).
// Nothing when the spec is not valid or no length up to twice the estimate keeps it.
std::optional<std::vector<float>> designBandFilter(const BandFilterSpec& spec);

// An upper bound on the worst deviation of odd symmetric taps' response from the promise over every
// frequency, not only a grid's: |H| - 1 in the flat band, |H| in the stopbands, their edges
// included. The grid's worst plus the bound between its points (the response's curvature). The
// grid's own values come from a float FFT, so the bound holds to that FFT's rounding (~1e-7 of
// the taps' sum here, against a 1e-3 promise), not exactly. Taps of odd length, symmetric, at
// most kMaxBandFilterTaps (asserted).
double bandFilterWorstError(std::span<const float> taps, const BandFilterSpec& spec);

}  // namespace ultra::dsp
