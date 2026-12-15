// A failed decode's extrinsic information as soft data symbols (phy/ofdm_soft_data.hpp): the
// constellation's mean and variance under the bits' probabilities, the cell's own reading left out.

#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/ofdm_soft_data.hpp"

namespace ultra::phy {

namespace {

OfdmTables tablesOf(Modulation modulation) {
    return ofdmTables({.geometry = kWideOfdm,
                       .modulation = modulation,
                       .pilot_spacing = 8,
                       .air_bits = std::size_t{648} * 4});
}

// Air bit a of a fixed pattern: 1 where a % 3 == 1.
bool sentOne(std::size_t a) {
    return a % 3 == 1;
}

// Data cell d's point as the modulator maps the pattern (MSB first; bits past the air bits 0).
dsp::Complex sentPoint(const OfdmTables& tables, std::size_t d) {
    const Constellation& k = tables.constellation;
    std::size_t label = 0;
    for (std::size_t b = 0; b < k.bits; ++b) {
        const std::size_t a = d * k.bits + b;
        label = (label << 1U) | (a < tables.shape.air_bits && sentOne(a) ? 1U : 0U);
    }
    return k.points[label];
}

std::size_t dataCells(const OfdmTables& tables) {
    std::size_t cells = 0;
    for (const std::int32_t role : tables.roles)
        cells += role >= 0 ? 1 : 0;
    return cells;
}

}  // namespace

// Certain extrinsic information gives the symbols sent, exactly; none gives the constellation's
// mean (0) and its whole power as the variance, whatever the cell's own reading said.
ULTRA_TEST(extrinsicSymbolsAreCertainOnlyWhereTheDecoderIs) {
    for (const Modulation m :
         {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16, Modulation::Qam64}) {
        const OfdmTables tables = tablesOf(m);
        const std::size_t air = tables.shape.air_bits;
        std::vector<float> input(air);
        std::vector<float> certain(air);
        for (std::size_t a = 0; a < air; ++a) {
            input[a] = sentOne(a) ? 7.0F : -7.0F;  // the cell's own reading, wrong on every bit
            certain[a] = input[a] + (sentOne(a) ? -60.0F : 60.0F);
        }
        const std::vector<DataSymbol> known = extrinsicSymbols(tables, input, certain, 1.0);
        const std::vector<DataSymbol> blank = extrinsicSymbols(tables, input, input, 1.0);
        CHECK(known.size() == dataCells(tables));
        CHECK(blank.size() == known.size());
        double error = 0.0;
        double mean = 0.0;
        double variance = 0.0;
        for (std::size_t d = 0; d < known.size(); ++d) {
            error = std::max(error,
                             static_cast<double>(std::abs(known[d].mean - sentPoint(tables, d))) +
                                 known[d].variance);
            mean = std::max(mean, static_cast<double>(std::abs(blank[d].mean)));
            variance += blank[d].variance / static_cast<double>(blank.size());
        }
        CHECK(error < 1e-5);
        CHECK(mean < 1e-5);
        CHECK(std::abs(variance - 1.0) < 0.05);  // the constellation's unit mean power
    }
}

// The scale moves a symbol between the two: half the LLR leaves a QPSK bit's mean at
// tanh(L/4) of the point's, not tanh(L/2); infinite LLRs (known bits) stay certain and NaN unknown.
ULTRA_TEST(theExtrinsicScaleAndItsLimits) {
    const OfdmTables tables = tablesOf(Modulation::Qpsk);
    const std::size_t air = tables.shape.air_bits;
    std::vector<float> input(air, 0.0F);
    std::vector<float> posterior(air, 2.0F);  // every bit 0, L = 2
    const std::vector<DataSymbol> full = extrinsicSymbols(tables, input, posterior, 1.0);
    const std::vector<DataSymbol> half = extrinsicSymbols(tables, input, posterior, 0.5);
    // Gray QPSK: each bit one axis, so both bits at L leave the cell at tanh(L/2) x the point.
    const std::complex<double> point(tables.constellation.points[0]);
    CHECK(std::abs(std::complex<double>(full[0].mean) - point * std::tanh(1.0)) < 1e-5);
    CHECK(std::abs(std::complex<double>(half[0].mean) - point * std::tanh(0.5)) < 1e-5);
    // One bit certain, the other unknown: the mean sits on the certain bit's axis at its full
    // coordinate (|point| / sqrt 2), the variance the unknown axis's power.
    posterior[0] = std::numeric_limits<float>::infinity();
    posterior[1] = std::numeric_limits<float>::quiet_NaN();
    const std::vector<DataSymbol> edge = extrinsicSymbols(tables, input, posterior, 0.5);
    CHECK(std::abs(std::abs(std::complex<double>(edge[0].mean)) -
                   std::abs(point) / std::sqrt(2.0)) < 1e-6);
    CHECK(std::abs(edge[0].variance - 0.5) < 1e-6);
    CHECK(extrinsicSymbols(tables, std::vector<float>(air - 1), posterior, 1.0).empty());
}

}  // namespace ultra::phy
