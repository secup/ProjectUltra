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

namespace {

bool labelBit(std::size_t label, std::size_t bit, std::size_t bits) {
    return ((label >> (bits - 1 - bit)) & 1U) != 0;
}

// A hypothesis's a priori weight from the bits of its label other than `bit`: each such bit's
// log-probability of its value there, less the larger of its two log-probabilities (a constant
// per bit, which cancels in the read bit's ratio). With L = ln P(0) - ln P(1) that is min(L, 0)
// for a 0 and min(-L, 0) for a 1: 0 for the likelier value, -|L| for the other. A certain bit (L
// infinite) gives 0 or -inf, never inf - inf, and nothing needs a clip.
double otherBitsWeight(std::size_t label, std::size_t bit, std::span<const float> prior) {
    double weight = 0.0;
    for (std::size_t other = 0; other < prior.size(); ++other) {
        if (other == bit) continue;
        const auto llr = static_cast<double>(prior[other]);
        weight += std::min(labelBit(label, other, prior.size()) ? -llr : llr, 0.0);
    }
    return weight;
}

}  // namespace

void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<const float> prior, std::span<float> llrs) {
    assert(labels.size() == metric.size() && (prior.empty() || prior.size() == llrs.size()));
    for (std::size_t bit = 0; bit < llrs.size(); ++bit) {
        double zero = -std::numeric_limits<double>::infinity();
        double one = -std::numeric_limits<double>::infinity();
        for (std::size_t h = 0; h < metric.size(); ++h) {
            double& side = labelBit(labels[h], bit, llrs.size()) ? one : zero;
            const double weighed =
                prior.empty() ? metric[h] : metric[h] + otherBitsWeight(labels[h], bit, prior);
            side = logSumExp(side, weighed);
        }
        llrs[bit] = static_cast<float>(zero - one);
    }
}

void marginalise(std::span<const double> metric, std::span<const std::size_t> labels,
                 std::span<float> llrs) {
    marginalise(metric, labels, {}, llrs);
}

void SoftSymbols::reset(std::span<const std::size_t> group_labels, std::size_t bits,
                        std::size_t groups) {
    labels = group_labels;
    bits_per_group = bits;
    metric.assign(groups * group_labels.size(), 0.0);
}

void SoftSymbols::add(const SoftSymbols& other) {
    assert(other.labels.size() == labels.size() && other.metric.size() == metric.size());
    for (std::size_t i = 0; i < metric.size(); ++i)
        metric[i] += other.metric[i];
}

void softBits(const SoftSymbols& symbols, std::span<const float> prior, std::span<float> llrs) {
    const std::size_t hypotheses = symbols.labels.size();
    const std::size_t groups = hypotheses > 0 ? symbols.metric.size() / hypotheses : 0;
    const std::size_t bits = symbols.bits_per_group;
    assert(llrs.size() == groups * bits && (prior.empty() || prior.size() == llrs.size()));
    for (std::size_t g = 0; g < groups; ++g) {
        marginalise(std::span(symbols.metric).subspan(g * hypotheses, hypotheses), symbols.labels,
                    prior.empty() ? prior : prior.subspan(g * bits, bits),
                    llrs.subspan(g * bits, bits));
    }
}

void softBits(const SoftSymbols& symbols, std::span<float> llrs) {
    softBits(symbols, {}, llrs);
}

double bitInformation(std::span<const float> llrs) {
    if (llrs.empty()) return 0.0;
    double entropy = 0.0;  // nats
    for (const float llr : llrs) {
        // ln(1 / p) = ln(1 + e^a) and ln(1 / (1 - p)) = ln(1 + e^-a), each without overflow.
        const double a = std::abs(static_cast<double>(llr));
        const double tail = std::log1p(std::exp(-a));
        const double p = std::exp(-(a + tail));
        entropy += p * (a + tail) + (1.0 - p) * tail;
    }
    return 1.0 - entropy / (static_cast<double>(llrs.size()) * std::numbers::ln2);
}

}  // namespace ultra::phy
