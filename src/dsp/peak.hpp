#pragma once

// The peak between samples of a sampled maximum.

namespace ultra::dsp {

// The peak of the parabola through three equally spaced values, in spacings from the middle one,
// within +-1/2; 0 when the parabola is not concave.
double parabolicPeak(double left, double middle, double right);

}  // namespace ultra::dsp
