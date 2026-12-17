#pragma once

// The Kaiser window (Kaiser, 1974): w(u) = I0(beta sqrt(1 - u^2)) / I0(beta) for |u| <= 1. Its beta
// sets the sidelobe level, so a windowed design reaches a chosen attenuation; Kaiser's length
// formula then gives the taps a transition width needs.

#include <cstddef>

namespace ultra::dsp {

// The zeroth-order modified Bessel function of the first kind.
double besselI0(double x);

// Beta for a stopband attenuation (or passband error) in dB.
double kaiserBeta(double attenuation_db);

// Kaiser's estimate of the taps a design needs, from its attenuation and its transition width as a
// fraction of the sample rate. Only an estimate: designs measure their response and grow.
double kaiserLengthEstimate(double attenuation_db, double normalized_transition);

// The estimate rounded up to the next odd length: an odd, centred design is linear-phase with a
// whole-sample delay (and a Hilbert transformer of odd length has its zeros at 0 Hz and Nyquist).
std::size_t kaiserOddLength(double attenuation_db, double normalized_transition);

// The ideal lowpass's impulse response t taps from its centre, cutoff f in cycles per sample:
// 2 f sinc(2 f t). A windowed design multiplies it by its window.
double idealLowpassTap(double f, double t);

// The window of one beta, its normalisation computed once.
class KaiserWindow {
   public:
    explicit KaiserWindow(double beta);

    // The window at position u in [-1, 1]; 0 outside.
    double operator()(double u) const;

   private:
    double beta_;
    double inverse_peak_;
};

}  // namespace ultra::dsp
