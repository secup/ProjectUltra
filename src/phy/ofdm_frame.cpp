#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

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

// Envelope crest's oversampling: the envelope's peak between samples is read within 0.1 dB.
constexpr std::size_t kCrestOversampling = 4;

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
    if (rung == nullptr || rung->waveform != Waveform::Ofdm) return std::nullopt;
    const OfdmShape shape{.geometry = geometry,
                          .modulation = rung->modulation,
                          .pilot_spacing = pilotSpacing(geometry, *rung),
                          .air_bits = air_bits};
    if (!isValid(shape)) return std::nullopt;
    return shape;
}

namespace {

bool canModulateGeometry(const OfdmGeometry& geometry) {
    return geometry == kNarrowOfdm ||
           (geometry.fft_size == kWideOfdm.fft_size && geometry.carriers == kWideOfdm.carriers &&
            geometry.cp_samples >= kWideOfdm.cp_samples &&
            geometry.cp_samples <= geometry.fft_size);
}

}  // namespace

bool canModulate(const OfdmShape& shape) {
    if (!canModulateGeometry(shape.geometry)) return false;
    OfdmShape standard = shape;
    if (standard.geometry != kNarrowOfdm) standard.geometry = kWideOfdm;
    return isValid(standard);
}

bool taperOfdmEdges(const OfdmGeometry& geometry, OfdmTaper taper, std::span<float> samples,
                    OfdmEnds ends) {
    if (!canModulateGeometry(geometry) || taper.before > geometry.cp_samples ||
        taper.after > geometry.cp_samples - taper.before)
        return false;
    if (ends != OfdmEnds::Padded && ends != OfdmEnds::Trimmed) return false;
    const std::size_t overlap = taper.before + taper.after;
    const bool padded = ends == OfdmEnds::Padded;
    const std::size_t margins = padded ? overlap : 0;
    const std::size_t stride = symbolSamples(geometry);
    if (samples.size() <= margins || (samples.size() - margins) % stride != 0) return false;

    const auto train = samples.subspan(padded ? taper.before : 0, samples.size() - margins);
    for (std::size_t i = 0; i < overlap; ++i) {
        // One half-sample-centred weight per offset, shared by every boundary.
        const double sine = std::sin(std::numbers::pi * (static_cast<double>(i) + 0.5) /
                                     (2.0 * static_cast<double>(overlap)));
        const double rise = sine * sine;
        const bool before = i < taper.before;
        // Offsets in the old and new symbols. Extend the missing side by one FFT period.
        const std::size_t old = (before ? stride : geometry.cp_samples) + i - taper.before;
        const std::size_t next = (before ? geometry.fft_size : 0) + i - taper.before;
        if (padded || !before)
            samples[padded ? i : i - taper.before] = static_cast<float>(rise * train[next]);
        for (std::size_t join = stride; join < train.size(); join += stride) {
            // Each product rounds separately, just as when adding two cached members.
            const float left = static_cast<float>((1.0 - rise) * train[join - stride + old]);
            const float right = static_cast<float>(rise * train[join + next]);
            train[join + i - taper.before] = left + right;
        }
        if (padded || before)
            samples[train.size() + i - (padded ? 0 : taper.before)] =
                static_cast<float>((1.0 - rise) * train[train.size() - stride + old]);
    }
    return true;
}

bool isPilot(const OfdmShape& shape, std::size_t data_symbol, std::size_t carrier) {
    // Carrier and symbol congruent mod d: no sum to wrap, whatever d.
    const std::size_t d = shape.pilot_spacing;
    return carrier % d == data_symbol % d;
}

std::size_t dataSymbols(const OfdmShape& shape) {
    assert(canModulate(shape));
    const auto bits = static_cast<std::size_t>(bitsPerSymbol(shape.modulation));
    const std::size_t cells = shape.air_bits / bits + (shape.air_bits % bits != 0 ? 1 : 0);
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

double envelopeCrest(const OfdmGeometry& geometry, std::span<const dsp::Complex> cells) {
    const std::size_t length = kCrestOversampling * geometry.fft_size;
    std::vector<dsp::Complex> bins(length);
    for (std::size_t carrier = 0; carrier < geometry.carriers; ++carrier)
        bins[carrierBin(geometry, carrier)] = cells[carrier];
    const dsp::Fft fft(length);
    fft.inverse(bins);
    double peak = 0.0;
    double power = 0.0;
    for (const dsp::Complex sample : bins) {
        peak = std::max(peak, static_cast<double>(std::norm(sample)));
        power += static_cast<double>(std::norm(sample));
    }
    return peak / (power / static_cast<double>(length));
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
    const std::size_t bits = tables.constellation.bits;
    std::vector<dsp::Complex> cells(geometry.carriers);
    std::size_t next_bit = 0;
    for (std::size_t s = 0, symbols = dataSymbols(shape); s < symbols; ++s) {
        for (std::size_t carrier = 0; carrier < geometry.carriers; ++carrier) {
            const bool pilot = isPilot(shape, s, carrier);
            if (pilot || next_bit >= shape.air_bits) {
                cells[carrier] = knownCell(tables.constellation, s, carrier, pilot);
                continue;
            }
            std::size_t label = 0;
            for (std::size_t b = 0; b < bits; ++b, ++next_bit) {
                const bool one = next_bit < shape.air_bits &&
                                 ((air[next_bit / 8] >> (7 - next_bit % 8)) & 1U) != 0;
                label = (label << 1U) | (one ? 1U : 0U);
            }
            cells[carrier] = tables.constellation.points[label];
        }
        appendSymbol(geometry, fft, cells, scale, audio);
    }
}

}  // namespace ultra::phy
