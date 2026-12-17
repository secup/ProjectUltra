#include "ofdm_fer/genie.hpp"

#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>
#include <vector>

namespace ultra::ofdmfer {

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
