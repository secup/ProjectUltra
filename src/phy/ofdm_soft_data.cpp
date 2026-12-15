#include "phy/ofdm_soft_data.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>

namespace ultra::phy {

namespace {

// P(bit = 0) of an extrinsic LLR (positive: 0): exact at +-infinity, 1/2 for NaN.
double zeroProbability(double llr) {
    if (std::isnan(llr)) return 0.5;
    return 1.0 / (1.0 + std::exp(-llr));
}

// The constellation's mean and the variance about it, each label weighted by its bits'
// probabilities (p0: each bit's P(0), MSB first).
DataSymbol symbolOf(const Constellation& k, std::span<const double> p0) {
    std::complex<double> mean = 0.0;
    double power = 0.0;
    for (std::size_t label = 0; label < k.points.size(); ++label) {
        double p = 1.0;
        for (std::size_t b = 0; b < k.bits; ++b)
            p *= ((label >> (k.bits - 1 - b)) & 1U) == 0 ? p0[b] : 1.0 - p0[b];
        const std::complex<double> x(k.points[label]);
        mean += p * x;
        power += p * std::norm(x);
    }
    return {.mean = dsp::Complex(mean),
            .variance = static_cast<float>(std::max(0.0, power - std::norm(mean)))};
}

}  // namespace

std::vector<DataSymbol> extrinsicSymbols(const OfdmTables& tables, std::span<const float> input,
                                         std::span<const float> posterior, double scale) {
    const Constellation& k = tables.constellation;
    const std::size_t air_bits = tables.shape.air_bits;
    if (input.size() < air_bits || posterior.size() < air_bits) return {};
    const auto cells = static_cast<std::size_t>(
        std::count_if(tables.roles.begin(), tables.roles.end(), [](std::int32_t r) { return r >= 0; }));
    std::vector<DataSymbol> data(cells);
    std::vector<double> p0(k.bits);
    for (std::size_t d = 0; d < cells; ++d) {
        for (std::size_t b = 0; b < k.bits; ++b) {
            const std::size_t a = d * k.bits + b;
            p0[b] = a < air_bits ? zeroProbability(scale * (static_cast<double>(posterior[a]) -
                                                            static_cast<double>(input[a])))
                                 : 1.0;
        }
        data[d] = symbolOf(k, p0);
    }
    return data;
}

}  // namespace ultra::phy
