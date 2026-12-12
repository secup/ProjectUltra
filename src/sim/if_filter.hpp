#pragma once

// The receiving radio's IF filter, seen from its audio output: a linear-phase band filter on the
// received audio, noise included. A radio states a filter by its -6 dB edges, so low_hz and
// high_hz are the -6 dB points; the response is flat within 10^(-kIfStopbandDb / 20) from
// low_hz + transition_hz / 2 to high_hz - transition_hz / 2 and that far down outside
// low_hz - transition_hz / 2 .. high_hz + transition_hz / 2.

#include <vector>

#include "dsp/fft.hpp"

namespace ultra::sim {

struct IfFilterConfig {
    double low_hz;
    double high_hz;
    double transition_hz =
        100.0;  // flat to 60 dB down: DSP radios 50-150 Hz, crystal filters wider
};

// A radio filter's ultimate rejection: 60-80 dB.
inline constexpr double kIfStopbandDb = 60.0;

// The filter's taps: odd length, symmetric (real), the length grown until the measured response
// keeps the promise above.
std::vector<dsp::Complex> ifFilterTaps(const IfFilterConfig& config, double sample_rate_hz);

// The worst deviation of the taps' response from the promise: |H| - 1 in the passband, |H| in the
// stopbands. Exposed for tests.
double ifFilterWorstError(const std::vector<dsp::Complex>& taps, const IfFilterConfig& config,
                          double sample_rate_hz);

}  // namespace ultra::sim
