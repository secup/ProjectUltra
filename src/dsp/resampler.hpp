#pragma once

// A converter between two sample clocks that nearly agree, such as two sound cards: a stream
// sampled on one clock, read where the other clock's samples fall. Output m is the input at
// position m * step, in input samples from the first input sample.
//
// The interpolator is a Kaiser-windowed sinc cut off at Nyquist. At fractional position mu its
// response is H_mu(f) = sum_j h(mu - j) exp(-i 2 pi f (mu - j) / fs); for every mu and every f
// below passband_hz, |H_mu(f) - 1| <= 10^(-error_db / 20). That bound is a tone's whole error,
// amplitude and phase. The sinc's transition runs from passband_hz to fs - passband_hz, so a few
// taps suffice. Content above passband_hz is not anti-aliased: with the step this close to 1 it
// stays near its own frequency, outside the passband.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "dsp/kaiser.hpp"

namespace ultra::dsp {

// The accuracy a converter promises, and the band it promises it over.
struct ResamplerDesign {
    double passband_hz;
    double error_db;
};

// The resampler's design range, not a clock claim: no pair of sound cards is 500 ppm apart (the
// physical bound, sync::ClockTracker::kMaxPlausibleSlope), and 1 % leaves room for exaggerated
// tests. A larger ratio would need an anti-alias cutoff below Nyquist.
inline constexpr double kMaxStepOffset = 0.01;

class Resampler {
   public:
    // step: input samples per output sample, within kMaxStepOffset of 1.
    Resampler(const ResamplerDesign& design, double sample_rate_hz, double step);

    // Takes the next input samples and appends every output they complete. Output m needs input
    // up to floor(m * step) + halfWidth(); input before the stream's start reads as zero.
    void process(std::span<const float> input, std::vector<float>& output);

    std::size_t halfWidth() const { return half_width_; }

   private:
    double kernel(double t) const;
    float interpolate(double position) const;

    double step_;
    std::size_t half_width_;
    KaiserWindow window_;
    std::vector<float> history_;  // input samples from index base_ on
    std::int64_t base_;
    std::int64_t next_output_ = 0;
};

// The half width a design needs and the worst error it then has, measured: |H_mu(f) - 1| over a
// grid of fractional positions and frequencies up to passband_hz. Exposed for tests.
std::size_t resamplerHalfWidth(const ResamplerDesign& design, double sample_rate_hz);
double resamplerWorstError(std::size_t half_width, const ResamplerDesign& design,
                           double sample_rate_hz);

}  // namespace ultra::dsp
