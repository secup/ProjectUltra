#pragma once

// The Kaiser window (Kaiser, 1974): w(u) = I0(beta sqrt(1 - u^2)) / I0(beta) for |u| <= 1. Its beta
// sets the sidelobe level, so a windowed design reaches a chosen attenuation; Kaiser's length
// formula then gives the taps a transition width needs.

namespace ultra::dsp {

// The zeroth-order modified Bessel function of the first kind.
double besselI0(double x);

// Beta for a stopband attenuation (or passband error) in dB.
double kaiserBeta(double attenuation_db);

// Kaiser's estimate of the taps a design needs, from its attenuation and its transition width as a
// fraction of the sample rate. Only an estimate: designs measure their response and grow.
double kaiserLengthEstimate(double attenuation_db, double normalized_transition);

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
