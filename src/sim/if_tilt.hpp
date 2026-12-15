#pragma once

// The receive chain's passband tilt (IfFilterConfig::tilt_db) as heard at the radio's audio
// output. The crystal filter's slope, the audio coupling and any EQ move the gain a few dB across
// the passband, roughly linearly in dB, and they shape the signal and the antenna noise alike.
// The IF filter (sim/if_filter.hpp) convolves its band taps with the FIR designed here.
//
// The gain: T(f) = 10^(tilt_db (f - m) / (high_hz - low_hz) / 20), with m the midpoint of the
// -6 dB edges. It is 0 dB at m and tilt_db higher at high_hz than at low_hz.
//
// The FIR is odd-length and symmetric (linear phase): the shortest, from one tap up, whose
// zero-phase response stays within 10^(-kIfStopbandDb / 20) of T, read relative to T, over the
// fitted range low_hz - transition_hz / 2 .. high_hz + transition_hz / 2 (wherever the band
// filter is above its stopband). The bound covers the continuum (dsp/response_bound.hpp), not
// only a grid. That error budget is the band filter's own flatness, so the tilted filter keeps
// one budget. With no tilt the FIR is the unit impulse.

#include <optional>
#include <span>
#include <vector>

#include "dsp/response_bound.hpp"
#include "sim/if_filter.hpp"

namespace ultra::sim {

// T(f), the chain's amplitude gain at f_hz.
double ifTiltGain(const IfFilterConfig& config, double f_hz);

// T over from_hz..to_hz as the response bound reads it: a deviation relative to T.
dsp::ResponseBand ifTiltBand(const IfFilterConfig& config, double from_hz, double to_hz);

// A bound on |H| of odd symmetric taps outside the fitted range, where the band filter is in its
// stopbands (dsp::worstDeviationBound, its grid refined to `tolerance`).
double peakOutsideFittedRange(std::span<const float> taps, const IfFilterConfig& config,
                              double tolerance);

struct IfTilt {
    std::vector<float> taps;  // odd length, symmetric
    double worst_error;       // a bound on |H / T - 1| over the fitted range, within the budget
    double outside_peak;      // a bound on |H| outside the fitted range: the band's stopbands
};

// The tilt FIR. Nothing when the config is not valid, or when no length up to the band filter's
// Kaiser estimate (kIfStopbandDb, the config's transition) keeps the budget: a tilt that needs
// more taps than the filter it shapes is steeper than the model carries.
std::optional<IfTilt> designIfTilt(const IfFilterConfig& config);

}  // namespace ultra::sim
