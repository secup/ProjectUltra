#include "dsp/peak.hpp"

#include <algorithm>

namespace ultra::dsp {

double parabolicPeak(double left, double middle, double right) {
    const double curvature = left - 2.0 * middle + right;
    if (curvature >= 0.0) return 0.0;
    return std::clamp(0.5 * (left - right) / curvature, -0.5, 0.5);
}

}  // namespace ultra::dsp
