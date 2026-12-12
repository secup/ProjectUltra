#include "phy/soft_bits.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>

#include "dsp/kaiser.hpp"

namespace ultra::phy {

void ricianLaws(std::span<const EnergyMoments> bins, double noise, std::span<RicianLaw> laws) {
    assert(laws.size() == bins.size());
    double excess = 0.0;  // the variance beyond what a pure line would give
    double powers = 0.0;  // sum of P^2
    for (const EnergyMoments& bin : bins) {
        const double power = std::max(0.0, bin.mean - noise);
        excess += bin.variance - 2.0 * power * noise - noise * noise;
        powers += power * power;
    }
    const double rho = powers > 0.0 ? std::sqrt(std::clamp(1.0 - excess / powers, 0.0, 1.0)) : 1.0;
    for (std::size_t n = 0; n < bins.size(); ++n) {
        const double power = std::max(0.0, bins[n].mean - noise);
        laws[n] = {.a2 = rho * power, .v = (1.0 - rho) * power + noise};
    }
}

// Exact below 30; above, Hankel's expansion (its next term is under 3e-6 there).
double logBesselI0(double x) {
    if (x < 30.0) return std::log(dsp::besselI0(x));
    return x - 0.5 * std::log(2.0 * std::numbers::pi * x) +
           std::log1p(1.0 / (8.0 * x) + 9.0 / (128.0 * x * x));
}

double logSumExp(double a, double b) {
    if (std::isinf(a) && a < 0.0) return b;
    if (std::isinf(b) && b < 0.0) return a;
    return std::max(a, b) + std::log1p(std::exp(-std::abs(a - b)));
}

void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<float> llrs) {
    assert(labels.size() == metric.size());
    for (std::size_t bit = 0; bit < llrs.size(); ++bit) {
        const std::size_t mask = std::size_t{1} << (llrs.size() - 1 - bit);
        double zero = -std::numeric_limits<double>::infinity();
        double one = -std::numeric_limits<double>::infinity();
        for (std::size_t h = 0; h < metric.size(); ++h) {
            double& side = (labels[h] & mask) != 0 ? one : zero;
            side = logSumExp(side, metric[h]);
        }
        llrs[bit] = static_cast<float>(zero - one);
    }
}

}  // namespace ultra::phy
