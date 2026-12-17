#include <algorithm>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phy/constellation.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/soft_bits.hpp"

namespace ultra::phy {

void OfdmSoftCells::add(const OfdmSoftCells& other) {
    if (other.cells.size() != cells.size()) return;
    for (std::size_t i = 0; i < cells.size(); ++i) {
        cells[i].z += other.cells[i].z;
        cells[i].g += other.cells[i].g;
    }
}

void ofdmSoftCells(const OfdmTables& tables, const OfdmCells& cells,
                   const ChannelEstimate& estimate, const CellNoise& noise, OfdmSoftCells& soft) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    soft.cells.assign(dataCellCount(tables.shape), CellStatistic{});
    // Inputs that do not fit the tables (no estimate: estimateChannel refused the frame) leave
    // every cell an erasure. Sizes are divided, not multiplied, so none can wrap.
    if (carriers == 0 || cells.carriers != carriers || cells.symbols() < kLtsSymbols ||
        cells.y.size() % carriers != 0 || cells.y.size() / carriers != cells.symbols() ||
        noise.per_carrier.size() != carriers)
        return;
    const std::size_t symbols = cells.symbols() - kLtsSymbols;
    if (tables.roles.size() / carriers < symbols || estimate.h.size() / carriers != symbols ||
        estimate.h.size() % carriers != 0 || estimate.error.size() != estimate.h.size())
        return;
    const double rounding = cellRounding(tables.shape.geometry);
    for (std::size_t i = 0; i < symbols * carriers; ++i) {
        const std::size_t s = i / carriers;
        const std::size_t c = i % carriers;
        const std::int32_t role = tables.roles[i];
        if (role < 0 || cells.heard[kLtsSymbols + s] == 0) continue;
        const std::complex<double> h(estimate.h[i]);
        const double v =
            std::max(noise.per_carrier[c] + noise.distortion * std::norm(h) + estimate.error[i],
                     rounding * std::norm(h));
        if (!(v > 0.0)) continue;
        soft.cells[static_cast<std::size_t>(role)] = {
            .z =
                dsp::Complex(std::conj(h) * std::complex<double>(cells.at(kLtsSymbols + s, c)) / v),
            .g = static_cast<float>(std::norm(h) / v)};
    }
}

void ofdmLlrs(const OfdmTables& tables, const OfdmSoftCells& soft, std::span<float> llrs) {
    const Constellation& constellation = tables.constellation;
    const std::size_t bits = constellation.bits;
    std::fill(llrs.begin(), llrs.end(), 0.0F);
    if (llrs.size() != tables.shape.air_bits || soft.cells.size() != dataCellCount(tables.shape))
        return;
    std::vector<double> metric(constellation.points.size());
    for (std::size_t i = 0; i < soft.cells.size(); ++i) {
        const std::size_t first = i * bits;
        cellLlrs(constellation, soft.cells[i], metric,
                 llrs.subspan(first, std::min(bits, llrs.size() - first)));
    }
}

}  // namespace ultra::phy
