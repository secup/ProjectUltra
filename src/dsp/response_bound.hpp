#pragma once

// How far an odd symmetric (linear-phase) filter's response strays from a target over every
// frequency of a band, not only a grid's. The zero-phase response H(f) = h[c] + 2 sum_j h[c + j]
// cos(2 pi j f / fs) is real and its second derivative is bounded, so between two points d apart
// it lies within M2 d^2 / 8 of the straight line through them; so does its deviation from a
// target whose own second derivative is bounded. The band filter's promise (dsp/band_filter.hpp)
// and the simulated receiver's tilt (sim/if_tilt.hpp) are both checked this way.

#include <cstddef>
#include <span>

namespace ultra::dsp {

// Frequencies from_hz..to_hz and the response wanted there: gain times e^(log_slope_per_hz (f -
// from_hz)), so 1 over a flat band, 0 over a stopband and an exponential where the gain runs
// linear in dB. The deviation |H(f) - target(f)| is read relative to the target when `relative`
// (the gain then positive), as it is otherwise.
struct ResponseBand {
    double from_hz;
    double to_hz;
    double gain;
    double log_slope_per_hz;
    bool relative;
};

// The largest grid the bound reads: 2^22 points (32 MiB of spectrum). A design, done once and
// cached, never in the audio callback.
inline constexpr std::size_t kMaxResponseGrid = std::size_t{1} << 22U;

// An upper bound on the worst deviation over every band, every frequency in it and its edges: the
// worst at the grid's points and the bands' exact edges, plus the bound between grid points (the
// response's curvature and the target's). The grid, a power of two at least 8 times the taps, is
// refined until that bound is within `tolerance` (response units), up to kMaxResponseGrid; past
// it the bound is what it is, larger but still true. The grid's values come from a float FFT, so
// the bound holds to that FFT's rounding (~1e-7 of the taps' sum). Taps of odd length, symmetric,
// at most kMaxResponseGrid / 8 (asserted).
double worstDeviationBound(std::span<const float> taps, std::span<const ResponseBand> bands,
                           double tolerance);

}  // namespace ultra::dsp
