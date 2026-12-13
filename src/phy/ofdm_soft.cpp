#include <algorithm>
#include <cassert>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "phy/constellation.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/soft_bits.hpp"

namespace ultra::phy {

namespace {

std::size_t dataCellsOf(const OfdmTables& tables) {
    const std::size_t bits = tables.constellation.bits;
    return (tables.shape.air_bits + bits - 1) / bits;
}

// The partial last cell's LLRs: only the points whose bits past the air bits are 0 (the LSBs, as
// the modulator fills a label MSB first), marginalised over its `real` leading bits.
void partialCellLlrs(const Constellation& constellation, const CellStatistic& cell,
                     std::size_t real, std::span<float> llrs) {
    const std::size_t pinned = constellation.bits - real;
    const std::size_t mask = (std::size_t{1} << pinned) - 1;
    std::vector<double> metric;
    std::vector<std::size_t> labels;
    const std::complex<double> z(cell.z);
    for (std::size_t h = 0; h < constellation.points.size(); ++h) {
        if ((constellation.labels[h] & mask) != 0) continue;
        const std::complex<double> s(constellation.points[h]);
        metric.push_back(2.0 * (std::conj(s) * z).real() - cell.g * std::norm(s));
        labels.push_back(constellation.labels[h] >> pinned);
    }
    marginalise(metric, labels, llrs.first(real));
}

}  // namespace

void OfdmSoftCells::add(const OfdmSoftCells& other) {
    assert(other.cells.size() == cells.size());
    for (std::size_t i = 0; i < cells.size(); ++i) {
        cells[i].z += other.cells[i].z;
        cells[i].g += other.cells[i].g;
    }
}

void ofdmSoftCells(const OfdmTables& tables, const OfdmCells& cells,
                   const ChannelEstimate& estimate, const CellNoise& noise, OfdmSoftCells& soft) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    const std::size_t symbols = cells.symbols() - kLtsSymbols;
    assert(noise.per_carrier.size() == carriers && estimate.h.size() == symbols * carriers);
    soft.cells.assign(dataCellsOf(tables), CellStatistic{});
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
    assert(llrs.size() == tables.shape.air_bits && soft.cells.size() == dataCellsOf(tables));
    std::vector<double> metric(constellation.points.size());
    std::vector<float> cell_llrs(bits);
    for (std::size_t i = 0; i < soft.cells.size(); ++i) {
        const std::size_t first = i * bits;
        const std::size_t real = std::min(bits, llrs.size() - first);
        if (real == bits) {
            cellLlrs(constellation, soft.cells[i], metric, llrs.subspan(first, bits));
        } else {
            partialCellLlrs(constellation, soft.cells[i], real, cell_llrs);
            std::copy_n(cell_llrs.begin(), real, llrs.begin() + static_cast<std::ptrdiff_t>(first));
        }
    }
}

}  // namespace ultra::phy
