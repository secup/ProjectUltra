#include "phy/constellation.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <vector>

#include "phy/soft_bits.hpp"

namespace ultra::phy {

namespace {

std::size_t gray(std::size_t index) {
    return index ^ (index >> 1);
}

Constellation withLabels(std::size_t bits) {
    Constellation constellation;
    constellation.bits = bits;
    constellation.points.resize(std::size_t{1} << bits);
    constellation.labels.resize(constellation.points.size());
    for (std::size_t label = 0; label < constellation.labels.size(); ++label)
        constellation.labels[label] = label;
    return constellation;
}

Constellation psk(std::size_t bits) {
    Constellation constellation = withLabels(bits);
    const auto m = static_cast<double>(constellation.points.size());
    for (std::size_t p = 0; p < constellation.points.size(); ++p) {
        const double angle = (2.0 * static_cast<double>(p) + 1.0) * std::numbers::pi / m;
        constellation.points[gray(p)] = {static_cast<float>(std::cos(angle)),
                                         static_cast<float>(std::sin(angle))};
    }
    return constellation;
}

// Two Gray-labelled axes: level l of L at 2 l - (L - 1) units, I's bits first. The mean power of
// L odd-spaced levels is (L^2 - 1) / 3 units^2 per axis.
Constellation qam(std::size_t bits) {
    Constellation constellation = withLabels(bits);
    const std::size_t bits_i = (bits + 1) / 2;
    const std::size_t bits_q = bits - bits_i;
    const std::size_t levels_i = std::size_t{1} << bits_i;
    const std::size_t levels_q = std::size_t{1} << bits_q;
    const auto power = [](std::size_t levels) {
        const auto l = static_cast<double>(levels);
        return (l * l - 1.0) / 3.0;
    };
    const double unit = 1.0 / std::sqrt(power(levels_i) + power(levels_q));
    for (std::size_t li = 0; li < levels_i; ++li) {
        for (std::size_t lq = 0; lq < levels_q; ++lq) {
            const double i = (2.0 * static_cast<double>(li) - static_cast<double>(levels_i - 1));
            const double q = (2.0 * static_cast<double>(lq) - static_cast<double>(levels_q - 1));
            constellation.points[(gray(li) << bits_q) | gray(lq)] = {static_cast<float>(unit * i),
                                                                     static_cast<float>(unit * q)};
        }
    }
    return constellation;
}

// The Sturm count: eigenvalues below x of the Hermite weight's Jacobi matrix (zero diagonal,
// off-diagonal sqrt(k / 2)).
std::size_t eigenvaluesBelow(std::size_t order, double x) {
    std::size_t count = 0;
    double q = -x;
    for (std::size_t k = 0;; ++k) {
        if (q < 0.0) ++count;
        if (k + 1 == order) break;
        if (q == 0.0) q = std::numeric_limits<double>::epsilon();
        q = -x - (static_cast<double>(k + 1) / 2.0) / q;
    }
    return count;
}

struct Quadrature {
    std::vector<double> nodes;
    std::vector<double> weights;  // sum to 1: the expectation over a standard normal / sqrt(2)
};

// Gauss-Hermite (weight e^(-x^2)) by Golub-Welsch: the nodes are the Jacobi matrix's eigenvalues,
// found by bisection on the Sturm count inside Gershgorin's bound; each weight is the inverse of
// the orthonormal polynomials' squares summed at its node (Christoffel), normalised to sum 1.
Quadrature gaussHermite(std::size_t order) {
    Quadrature rule;
    const double bound = 2.0 * std::sqrt(static_cast<double>(order) / 2.0) + 1.0;
    for (std::size_t i = 0; i < order; ++i) {
        double low = -bound;
        double high = bound;
        for (int step = 0; step < 200 && high - low > 1e-13; ++step) {
            const double mid = 0.5 * (low + high);
            (eigenvaluesBelow(order, mid) > i ? high : low) = mid;
        }
        const double x = 0.5 * (low + high);
        double previous = 0.0;
        double current = 1.0;  // orthonormal polynomials up to the constant pi^(-1/4)
        double sum = 1.0;
        for (std::size_t k = 0; k + 1 < order; ++k) {
            const auto kd = static_cast<double>(k);
            const double next =
                std::sqrt(2.0 / (kd + 1.0)) * x * current - std::sqrt(kd / (kd + 1.0)) * previous;
            previous = current;
            current = next;
            sum += current * current;
        }
        rule.nodes.push_back(x);
        rule.weights.push_back(1.0 / sum);
    }
    double total = 0.0;
    for (const double weight : rule.weights)
        total += weight;
    for (double& weight : rule.weights)
        weight /= total;
    return rule;
}

// Gauss-Hermite order per axis: exact for polynomials of degree 2 x 48 - 1 in the noise, so
// the information is resolved well past the SNRs any rung runs at (tested against Monte Carlo).
constexpr std::size_t kQuadratureOrder = 48;

// The information a received y leaves about the bits of `label`, summed over the bits: one less
// log2 of the likelihood of every point over that of the points sharing each bit with it. `same`
// is the caller's workspace, one per bit.
double bitInformation(const Constellation& constellation, dsp::Complex y, double inverse_noise,
                      std::size_t label, std::span<double> same) {
    const std::size_t points = constellation.points.size();
    double total = -std::numeric_limits<double>::infinity();
    std::fill(same.begin(), same.end(), -std::numeric_limits<double>::infinity());
    for (std::size_t other = 0; other < points; ++other) {
        const dsp::Complex d = y - constellation.points[other];
        const double metric = -static_cast<double>(std::norm(d)) * inverse_noise;
        total = logSumExp(total, metric);
        for (std::size_t bit = 0; bit < constellation.bits; ++bit) {
            const std::size_t mask = std::size_t{1} << (constellation.bits - 1 - bit);
            if ((other & mask) == (label & mask)) same[bit] = logSumExp(same[bit], metric);
        }
    }
    double information = 0.0;
    for (const double share : same)
        information += 1.0 - (total - share) / std::numbers::ln2;
    return information;
}

}  // namespace

Constellation constellationOf(Modulation modulation) {
    assert(modulation == Modulation::Qpsk || modulation == Modulation::Psk8 ||
           modulation == Modulation::Qam16 || modulation == Modulation::Qam32 ||
           modulation == Modulation::Qam64);
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(modulation));
    return modulation == Modulation::Psk8 ? psk(bits) : qam(bits);
}

void cellLlrs(const Constellation& constellation, const CellStatistic& cell,
              std::span<double> metric, std::span<float> llrs) {
    assert(metric.size() == constellation.points.size() && llrs.size() == constellation.bits);
    for (std::size_t label = 0; label < metric.size(); ++label) {
        const dsp::Complex s = constellation.points[label];
        const auto correlation = static_cast<double>((std::conj(s) * cell.z).real());
        metric[label] = 2.0 * correlation - static_cast<double>(cell.g * std::norm(s));
    }
    marginalise(metric, constellation.labels, llrs);
}

double bicmInformation(const Constellation& constellation, double snr) {
    static_assert(kQuadratureOrder > 0);
    const Quadrature rule = gaussHermite(kQuadratureOrder);
    // Complex noise of power 1 / snr: each part has variance 1 / (2 snr), so a node x of the
    // e^(-x^2) rule sits at x / sqrt(snr).
    const double scale = 1.0 / std::sqrt(snr);
    std::vector<double> same(constellation.bits);
    double information = 0.0;
    for (std::size_t label = 0; label < constellation.points.size(); ++label) {
        for (std::size_t a = 0; a < rule.nodes.size(); ++a) {
            for (std::size_t b = 0; b < rule.nodes.size(); ++b) {
                const dsp::Complex y = constellation.points[label] +
                                       dsp::Complex{static_cast<float>(rule.nodes[a] * scale),
                                                    static_cast<float>(rule.nodes[b] * scale)};
                information += rule.weights[a] * rule.weights[b] *
                               bitInformation(constellation, y, snr, label, same);
            }
        }
    }
    return information / static_cast<double>(constellation.points.size());
}

}  // namespace ultra::phy
