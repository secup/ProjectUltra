#include "phy/constellation.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>
#include <optional>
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

// A product constellation's split: each point's coordinate on one axis a function of its label's
// top high_bits bits alone, on the other of the remaining bits alone; high_is_real names the axis
// the top bits set. To within kSplitTolerance of the points' largest coordinate: phy's QPSK comes
// from angles whose cosines differ in the last float bit.
struct ProductSplit {
    std::size_t high_bits;
    bool high_is_real;
};

constexpr float kSplitTolerance = 1e-6F;

float coordinate(dsp::Complex point, bool real) {
    return real ? point.real() : point.imag();
}

std::optional<ProductSplit> productSplit(const Constellation& constellation) {
    float largest = 0.0F;
    for (const dsp::Complex point : constellation.points)
        largest = std::max({largest, std::abs(point.real()), std::abs(point.imag())});
    const float tolerance = kSplitTolerance * largest;
    for (std::size_t high = 1; high < constellation.bits; ++high) {
        const std::size_t low_bits = constellation.bits - high;
        const std::size_t low_mask = (std::size_t{1} << low_bits) - 1;
        for (const bool high_is_real : {true, false}) {
            bool product = true;
            for (std::size_t label = 0; label < constellation.points.size() && product; ++label) {
                const dsp::Complex point = constellation.points[label];
                // The point with the same top bits and the rest zero, and the one the other way.
                const dsp::Complex top = constellation.points[label & ~low_mask];
                const dsp::Complex rest = constellation.points[label & low_mask];
                product =
                    std::abs(coordinate(point, high_is_real) - coordinate(top, high_is_real)) <=
                        tolerance &&
                    std::abs(coordinate(point, !high_is_real) - coordinate(rest, !high_is_real)) <=
                        tolerance;
            }
            if (product) return ProductSplit{.high_bits = high, .high_is_real = high_is_real};
        }
    }
    return std::nullopt;
}

// One axis of a product constellation as a constellation on the real line: its levels at their
// own amplitudes, labelled by the bits that set them.
Constellation axisOf(const Constellation& constellation, const ProductSplit& split, bool top) {
    const std::size_t low_bits = constellation.bits - split.high_bits;
    const std::size_t bits = top ? split.high_bits : low_bits;
    const bool real = top == split.high_is_real;
    Constellation axis = withLabels(bits);
    for (std::size_t label = 0; label < axis.points.size(); ++label) {
        const dsp::Complex point = constellation.points[top ? label << low_bits : label];
        axis.points[label] = {coordinate(point, real), 0.0F};
    }
    return axis;
}

// An axis's information per level, in bits, under the real part of complex noise of power
// 1 / snr (variance 1 / (2 snr), a node x of the e^(-x^2) rule at x / sqrt(snr)).
double axisInformation(const Constellation& axis, double snr, const Quadrature& rule) {
    const double scale = 1.0 / std::sqrt(snr);
    std::vector<double> same(axis.bits);
    double information = 0.0;
    for (std::size_t label = 0; label < axis.points.size(); ++label) {
        for (std::size_t a = 0; a < rule.nodes.size(); ++a) {
            const dsp::Complex y =
                axis.points[label] + dsp::Complex{static_cast<float>(rule.nodes[a] * scale), 0.0F};
            information += rule.weights[a] * bitInformation(axis, y, snr, label, same);
        }
    }
    return information / static_cast<double>(axis.points.size());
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
    assert(metric.size() == constellation.points.size() && !llrs.empty() &&
           llrs.size() <= constellation.bits);
    const auto point_metric = [&cell](dsp::Complex s) {
        const auto correlation = static_cast<double>((std::conj(s) * cell.z).real());
        return 2.0 * correlation - static_cast<double>(cell.g * std::norm(s));
    };
    const std::size_t pinned = constellation.bits - llrs.size();
    if (pinned == 0) {
        for (std::size_t h = 0; h < metric.size(); ++h)
            metric[h] = point_metric(constellation.points[h]);
        marginalise(metric, constellation.labels, llrs);
        return;
    }
    const std::size_t mask = (std::size_t{1} << pinned) - 1;
    std::vector<std::size_t> labels;
    for (std::size_t h = 0; h < metric.size(); ++h) {
        if ((constellation.labels[h] & mask) != 0) continue;
        metric[labels.size()] = point_metric(constellation.points[h]);
        labels.push_back(constellation.labels[h] >> pinned);
    }
    marginalise(metric.first(labels.size()), labels, llrs);
}

double bicmInformationOverPlane(const Constellation& constellation, double snr, std::size_t order) {
    assert(order > 0);
    const Quadrature rule = gaussHermite(order);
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

double bicmInformation(const Constellation& constellation, double snr) {
    const std::optional<ProductSplit> split = productSplit(constellation);
    if (!split) return bicmInformationOverPlane(constellation, snr, kPlaneQuadratureOrder);
    static const Quadrature rule = gaussHermite(kQuadratureOrder);
    return axisInformation(axisOf(constellation, *split, true), snr, rule) +
           axisInformation(axisOf(constellation, *split, false), snr, rule);
}

}  // namespace ultra::phy
