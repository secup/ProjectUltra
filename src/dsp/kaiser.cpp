#include "dsp/kaiser.hpp"

#include <cmath>
#include <cstddef>
#include <numbers>

namespace ultra::dsp {

double besselI0(double x) {
    // The power series sum of ((x/2)^k / k!)^2. Every term is positive, so the sum is done when a
    // term no longer moves it; for the betas in use (below 20) that takes fewer than 40 terms.
    double sum = 1.0;
    double term = 1.0;
    for (int k = 1; k < 100; ++k) {
        const double ratio = x / (2.0 * k);
        term *= ratio * ratio;
        if (sum + term == sum) break;
        sum += term;
    }
    return sum;
}

double kaiserBeta(double attenuation_db) {
    if (attenuation_db > 50.0) return 0.1102 * (attenuation_db - 8.7);
    if (attenuation_db >= 21.0) {
        const double a = attenuation_db - 21.0;
        return 0.5842 * std::pow(a, 0.4) + 0.07886 * a;
    }
    return 0.0;
}

double kaiserLengthEstimate(double attenuation_db, double normalized_transition) {
    return (attenuation_db - 7.95) / (14.36 * normalized_transition) + 1.0;
}

std::size_t kaiserOddLength(double attenuation_db, double normalized_transition) {
    const auto length = static_cast<std::size_t>(
        std::ceil(kaiserLengthEstimate(attenuation_db, normalized_transition)));
    return length % 2 == 1 ? length : length + 1;
}

double idealLowpassTap(double f, double t) {
    return t == 0.0 ? 2.0 * f : std::sin(2.0 * std::numbers::pi * f * t) / (std::numbers::pi * t);
}

KaiserWindow::KaiserWindow(double beta) : beta_(beta), inverse_peak_(1.0 / besselI0(beta)) {}

double KaiserWindow::operator()(double u) const {
    if (std::abs(u) > 1.0) return 0.0;
    return besselI0(beta_ * std::sqrt(1.0 - u * u)) * inverse_peak_;
}

}  // namespace ultra::dsp
