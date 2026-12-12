#pragma once

// The analytic signal of a real audio stream: x + j * hilbert(x), whose spectrum is the input's
// above 0 Hz (doubled) and nothing below. Frequency shifts, envelopes and complex-baseband
// demodulation all start here.
//
// The filter is H(f) = 1 + sgn(f) realised as a unit impulse plus a Kaiser-windowed Hilbert
// transformer. The real part of the output is therefore exactly the input, delayed by
// delaySamples(); only the imaginary part carries the window's ripple. A tone at +f comes out
// at amplitude 1 (per unit cosine amplitude) and its image at -f at most 10^(-stopband_db / 20)
// of that, for every f from transition_hz to the sample rate's Nyquist minus transition_hz.

#include <cstddef>
#include <span>
#include <vector>

#include "dsp/fft.hpp"
#include "dsp/fir.hpp"

namespace ultra::dsp {

// The image rejection a design promises over its band, and the edge of that band.
struct AnalyticDesign {
    double transition_hz;
    double stopband_db;
};

// The filter's taps: odd length, centred, sized by Kaiser's formula for the transition from
// -transition_hz to +transition_hz.
std::vector<Complex> analyticTaps(const AnalyticDesign& design, double sample_rate_hz);

class AnalyticFilter {
   public:
    AnalyticFilter(const AnalyticDesign& design, double sample_rate_hz);

    Complex step(float input);
    void process(std::span<const float> input, std::span<Complex> output);

    // Output sample n is the analytic signal of input sample n - delaySamples().
    std::size_t delaySamples() const { return delay_; }

   private:
    FftFir fir_;
    std::size_t delay_;
};

}  // namespace ultra::dsp
