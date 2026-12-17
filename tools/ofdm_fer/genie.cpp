#include "ofdm_fer/genie.hpp"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

#include "base/bits.hpp"

namespace ultra::ofdmfer {

namespace {

// Data cell d's label: its bits from air, MSB-first, those past the air bits 0 (ofdmModulate's).
std::size_t labelOf(std::span<const std::uint8_t> air, std::size_t air_bits, std::size_t d,
                    std::size_t bits) {
    std::size_t label = 0;
    for (std::size_t b = 0; b < bits; ++b) {
        const std::size_t bit = d * bits + b;
        const bool one = bit < air_bits && bitOf(air, bit) != 0;
        label = (label << 1U) | (one ? 1U : 0U);
    }
    return label;
}

}  // namespace

std::vector<dsp::Complex> sentCells(const phy::OfdmTables& tables,
                                    std::span<const std::uint8_t> air) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::vector<dsp::Complex> out(tables.roles.size());
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        const std::size_t symbol = i / carriers;
        const std::size_t carrier = i % carriers;
        out[i] =
            role >= 0
                ? tables.constellation
                      .points[labelOf(air, tables.shape.air_bits, static_cast<std::size_t>(role),
                                      tables.constellation.bits)]
                : phy::knownCell(tables.constellation, symbol, carrier, role == phy::kPilotCell);
    }
    return out;
}

bool trueEstimate(const phy::OfdmTables& tables, const phy::OfdmCells& clean,
                  std::span<const dsp::Complex> sent, phy::ChannelEstimate& estimate) {
    estimate = {};
    const std::size_t carriers = tables.shape.geometry.carriers;
    const std::size_t symbols = phy::dataSymbols(tables.shape);
    if (clean.carriers != carriers || clean.symbols() < phy::kLtsSymbols + symbols ||
        sent.size() != symbols * carriers)
        return false;
    std::vector<dsp::Complex> h(sent.size());
    double power = 0.0;
    for (std::size_t i = 0; i < sent.size(); ++i) {
        if (std::norm(sent[i]) == 0.0F) return false;
        h[i] = clean.at(phy::kLtsSymbols + i / carriers, i % carriers) / sent[i];
        power += std::norm(std::complex<double>(h[i]));
    }
    estimate.h = std::move(h);
    estimate.error.assign(sent.size(), 0.0);
    estimate.power = power / static_cast<double>(sent.size());
    return true;
}

}  // namespace ultra::ofdmfer
