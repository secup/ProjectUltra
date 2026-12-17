#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/bits.hpp"
#include "base/splitmix64.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy {

namespace {

// The data cells of data symbol s: the carriers that are not its pilots.
std::size_t dataCells(const OfdmShape& shape, std::size_t data_symbol) {
    std::size_t cells = 0;
    for (std::size_t carrier = 0; carrier < shape.geometry.carriers; ++carrier)
        cells += isPilot(shape, data_symbol, carrier) ? 0 : 1;
    return cells;
}

// Appends one symbol, its CP then its FFT length, from `cells` (one per carrier).
void appendSymbol(const OfdmGeometry& geometry, const dsp::Fft& fft,
                  std::span<const dsp::Complex> cells, double scale, std::vector<float>& audio) {
    std::vector<dsp::Complex> bins(geometry.fft_size);
    for (std::size_t carrier = 0; carrier < geometry.carriers; ++carrier)
        bins[carrierBin(geometry, carrier)] = cells[carrier];
    fft.inverse(bins);
    for (std::size_t n = geometry.fft_size - geometry.cp_samples; n < geometry.fft_size; ++n)
        audio.push_back(static_cast<float>(scale * bins[n].real()));
    for (const dsp::Complex sample : bins)
        audio.push_back(static_cast<float>(scale * sample.real()));
}

}  // namespace

bool isValid(const OfdmShape& shape) {
    const bool coherent =
        shape.modulation == Modulation::Qpsk || shape.modulation == Modulation::Psk8 ||
        shape.modulation == Modulation::Qam16 || shape.modulation == Modulation::Qam32 ||
        shape.modulation == Modulation::Qam64;
    return (shape.geometry == kWideOfdm || shape.geometry == kNarrowOfdm) && coherent &&
           shape.pilot_spacing >= 2 && shape.air_bits > 0 && shape.air_bits <= kMaxOfdmAirBits;
}

std::optional<OfdmShape> ofdmShape(const OfdmGeometry& geometry, RungCode code,
                                   std::size_t air_bits) {
    const Rung* rung = rungOfCode(code);
    if (rung == nullptr || !isOfdm(*rung)) return std::nullopt;
    const OfdmShape shape{.geometry = geometry,
                          .modulation = rung->modulation,
                          .pilot_spacing = pilotSpacing(geometry),
                          .air_bits = air_bits};
    if (!isValid(shape)) return std::nullopt;
    return shape;
}

bool canModulate(const OfdmShape& shape) {
    OfdmShape standard = shape;
    if (shape.geometry.cp_samples >= kDesignDelaySamples &&
        shape.geometry.cp_samples <= kWideOfdm.fft_size) {
        standard.geometry.cp_samples = kWideOfdm.cp_samples;
        if (standard.geometry == kWideOfdm) return isValid(standard);
    }
    return isValid(shape);
}

bool isPilot(const OfdmShape& shape, std::size_t data_symbol, std::size_t carrier) {
    // Carrier and symbol congruent mod d: no sum to wrap, whatever d.
    const std::size_t d = shape.pilot_spacing;
    return carrier % d == data_symbol % d;
}

std::size_t dataCellCount(const OfdmShape& shape) {
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(shape.modulation));
    return (shape.air_bits + bits - 1) / bits;
}

std::size_t dataSymbols(const OfdmShape& shape) {
    assert(canModulate(shape));
    const std::size_t cells = dataCellCount(shape);
    std::size_t symbols = 0;
    for (std::size_t held = 0; held < cells; ++symbols)
        held += dataCells(shape, symbols);
    return symbols;
}

std::size_t frameSamples(const OfdmShape& shape) {
    return (kLtsSymbols + dataSymbols(shape)) * symbolSamples(shape.geometry);
}

dsp::Complex knownCell(const Constellation& constellation, std::size_t data_symbol,
                       std::size_t carrier, bool pilot) {
    // One draw per cell: the state is the cell's place, so any cell is drawn on its own.
    std::uint64_t state = (static_cast<std::uint64_t>(data_symbol) << 32U) | carrier;
    const std::uint64_t draw = splitmix64Next(state);
    if (pilot) return {(draw & 1U) != 0 ? -1.0F : 1.0F, 0.0F};
    return constellation.points[draw % constellation.points.size()];
}

std::vector<std::int32_t> cellRoles(const OfdmShape& shape) {
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(shape.modulation));
    const std::size_t symbols = dataSymbols(shape);
    std::vector<std::int32_t> roles(symbols * shape.geometry.carriers);
    std::size_t next = 0;
    for (std::size_t s = 0; s < symbols; ++s) {
        for (std::size_t c = 0; c < shape.geometry.carriers; ++c) {
            std::int32_t& role = roles[s * shape.geometry.carriers + c];
            if (isPilot(shape, s, c)) {
                role = kPilotCell;
            } else if (next * bits >= shape.air_bits) {
                role = kSpareCell;
            } else {
                role = static_cast<std::int32_t>(next++);
            }
        }
    }
    return roles;
}

OfdmTables ofdmTables(const OfdmShape& shape) {
    assert(canModulate(shape));
    return {.shape = shape,
            .constellation = constellationOf(shape.modulation),
            .lts = ltsCells(shape.geometry),
            .roles = cellRoles(shape)};
}

void ofdmModulate(const OfdmTables& tables, std::span<const std::uint8_t> air, double rms,
                  std::vector<float>& audio) {
    const OfdmShape& shape = tables.shape;
    const OfdmGeometry& geometry = shape.geometry;
    assert(air.size() * 8 >= shape.air_bits && tables.lts.size() == geometry.carriers);
    // Unit cells on N_c carriers through the 1/N inverse FFT give a real part of mean power
    // N_c / (2 N^2): scaled to rms^2.
    const auto n = static_cast<double>(geometry.fft_size);
    const double scale = rms * n * std::sqrt(2.0 / static_cast<double>(geometry.carriers));
    const dsp::Fft fft(geometry.fft_size);
    audio.reserve(audio.size() + frameSamples(shape));
    for (std::size_t s = 0; s < kLtsSymbols; ++s)
        appendSymbol(geometry, fft, tables.lts, scale, audio);
    const std::vector<dsp::Complex> cells = sentCells(tables, air);
    const std::span<const dsp::Complex> all(cells);
    for (std::size_t s = 0, symbols = dataSymbols(shape); s < symbols; ++s)
        appendSymbol(geometry, fft, all.subspan(s * geometry.carriers, geometry.carriers), scale,
                     audio);
}

dsp::Complex dataCellPoint(const OfdmTables& tables, std::span<const std::uint8_t> air,
                           std::size_t d) {
    const std::size_t bits = tables.constellation.bits;
    std::size_t label = 0;
    for (std::size_t bit = d * bits; bit < (d + 1) * bits; ++bit) {
        const bool one = bit < tables.shape.air_bits && bitOf(air, bit) != 0;
        label = (label << 1U) | (one ? 1U : 0U);
    }
    return tables.constellation.points[label];
}

std::vector<dsp::Complex> sentCells(const OfdmTables& tables, std::span<const std::uint8_t> air) {
    const std::size_t carriers = tables.shape.geometry.carriers;
    std::vector<dsp::Complex> cells(tables.roles.size());
    for (std::size_t i = 0; i < tables.roles.size(); ++i) {
        const std::int32_t role = tables.roles[i];
        cells[i] = role >= 0 ? dataCellPoint(tables, air, static_cast<std::size_t>(role))
                             : knownCell(tables.constellation, i / carriers, i % carriers,
                                         role == kPilotCell);
    }
    return cells;
}

}  // namespace ultra::phy
