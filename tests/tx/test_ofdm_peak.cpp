#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "check.hpp"
#include "dsp/fft.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

// A wideband 16QAM frame whose air bits all carry one label: every data cell is that one point.
struct OneLabelFrame {
    phy::OfdmTables tables;
    std::vector<float> reference;
};

OneLabelFrame oneLabelFrame(std::uint8_t byte) {
    constexpr std::size_t kAirBits = std::size_t{4} * 600;
    OneLabelFrame out{.tables = phy::ofdmTables({.geometry = phy::kWideOfdm,
                                                 .modulation = Modulation::Qam16,
                                                 .pilot_spacing = 8,
                                                 .air_bits = kAirBits}),
                      .reference = {}};
    const std::vector<std::uint8_t> air(kAirBits / 8, byte);
    phy::ofdmModulate(out.tables, air, 0.1, out.reference);
    return out;
}

std::vector<float> scaled(const std::vector<float>& audio, float gain) {
    std::vector<float> out(audio);
    for (float& s : out)
        s *= gain;
    return out;
}

}  // namespace

// Codex on b47adbbc: a payload's own mean cell power, not the constellation's unit mean. Frames
// of one 16QAM point each (labels 10 and 15: one far from the origin, one near it, checked below)
// at the same gain read that point's power times the gain's square; a reading referenced to the
// constellation's mean would give the gain's square for both.
ULTRA_TEST(aPayloadsOwnPointsSetItsDeliveredPower) {
    const phy::Constellation qam = phy::constellationOf(Modulation::Qam16);
    CHECK(std::norm(qam.points[10]) > 1.5 && std::norm(qam.points[15]) < 0.5);
    for (const std::uint8_t byte : {std::uint8_t{0xAA}, std::uint8_t{0xFF}}) {
        const OneLabelFrame frame = oneLabelFrame(byte);
        const double point = std::norm(qam.points[byte & 0x0FU]);
        const DataCellPowers powers =
            dataCellPowers(frame.tables, scaled(frame.reference, 2.0F), frame.reference);
        CHECK_NEAR(powers.total, 4.0 * point, 1e-4 * point);
        CHECK_NEAR(powers.coherent, powers.total, 1e-6 * powers.total);
    }
}

// Codex on b47adbbc: a distortion-free copy leaves no residual. In float, summing the cross term
// over a frame cancels to about -60 dB of spurious distortion; in double it stays under -100.
ULTRA_TEST(aCleanCopyLeavesNoResidual) {
    const OneLabelFrame frame = oneLabelFrame(0x5A);
    const DataCellPowers powers =
        dataCellPowers(frame.tables, scaled(frame.reference, 0.1F), frame.reference);
    CHECK(powers.coherent > 0.0);
    CHECK((powers.total - powers.coherent) / powers.coherent < 1e-10);
}

namespace {

// Adds `delta` to cell (data symbol d, carrier c) of `audio`: a cosine over that whole symbol at
// the carrier's bin (its mirror gets the conjugate).
void addToCell(const phy::OfdmGeometry& g, std::vector<float>& audio, std::size_t d, std::size_t c,
               std::complex<double> delta) {
    // The whole symbol, its CP included (the tone is cyclic in it, as a modulated cell is), so any
    // FFT window inside the CP reads delta: the receiver's sits defaultOfdmAdvance into it.
    const std::size_t start = (phy::kLtsSymbols + d) * phy::symbolSamples(g);
    const auto n_fft = static_cast<double>(g.fft_size);
    const auto bin = static_cast<double>(phy::carrierBin(g, c));
    for (std::size_t n = 0; n < phy::symbolSamples(g); ++n) {
        // Sample n of the symbol is body sample n - cp (mod the FFT size).
        const double body_n = static_cast<double>(n) - static_cast<double>(g.cp_samples);
        const double angle = 2.0 * std::numbers::pi * bin * body_n / n_fft;
        audio[start + n] +=
            static_cast<float>(2.0 / n_fft * (delta * std::polar(1.0, angle)).real());
    }
}

// The first carrier that holds data in two data symbols, and those symbols.
struct TwoCells {
    std::size_t carrier;
    std::size_t first;
    std::size_t second;
};

TwoCells twoDataCells(const phy::OfdmTables& tables) {
    const phy::OfdmGeometry& g = tables.shape.geometry;
    const std::size_t symbols = phy::dataSymbols(tables.shape);
    for (std::size_t c = 0; c < g.carriers; ++c) {
        std::vector<std::size_t> found;
        for (std::size_t d = 0; d < symbols && found.size() < 2; ++d)
            if (tables.roles[d * g.carriers + c] >= 0) found.push_back(d);
        if (found.size() == 2) return {c, found[0], found[1]};
    }
    return {0, 0, 0};
}

}  // namespace

// Codex on e094c995: a real distortion, not only a scaled copy. Opposite errors +e and -e on two
// cells of one carrier carrying the same point (one label, 0xAA: 10 in every cell) leave that
// carrier's coherent gain, so the coherent power, unchanged, and raise the total by 2 |e|^2 / M (M
// data cells; e in reference pilot units): a reading that returned the total for both would fail.
ULTRA_TEST(oppositeErrorsOnOneCarrierRaiseOnlyTheTotal) {
    const OneLabelFrame frame = oneLabelFrame(0xAA);
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    const DataCellPowers clean = dataCellPowers(frame.tables, frame.reference, frame.reference);
    CHECK(std::abs(clean.total - clean.coherent) < 1e-10 * clean.total);
    const TwoCells cells = twoDataCells(frame.tables);
    CHECK(cells.second > cells.first);
    // The pilot's cell magnitude, phy's unit, as symbolCells reads it.
    double unit = 0.0;
    for (std::size_t c = 0; c < g.carriers && unit == 0.0; ++c)
        if (frame.tables.roles[c] == phy::kPilotCell)
            unit = std::abs(symbolCells(g, frame.reference, phy::kLtsSymbols)[c]);
    CHECK(unit > 0.0);
    constexpr double kError = 0.3;  // pilot units
    const std::complex<double> e = std::polar(kError * unit, 0.7);
    std::vector<float> rendered(frame.reference);
    addToCell(g, rendered, cells.first, cells.carrier, e);
    addToCell(g, rendered, cells.second, cells.carrier, -e);
    // The cell moves by e read at the body; the receiver's window, defaultOfdmAdvance earlier,
    // reads it turned by the carrier's phase over the advance (Codex on 2309949d: 24 samples of
    // bin 3 at CP 128 turn it 0.44 of |e| away).
    const auto moved_at = [&](CellAperture aperture) {
        const std::size_t symbol = phy::kLtsSymbols + cells.first;
        const auto d = symbolCells(g, rendered, symbol, aperture)[cells.carrier] -
                       symbolCells(g, frame.reference, symbol, aperture)[cells.carrier];
        return std::complex<double>(d.real(), d.imag());
    };
    CHECK(std::abs(moved_at(CellAperture::Body) - e) < 1e-3 * std::abs(e));
    const double turn =
        -2.0 * std::numbers::pi * static_cast<double>(phy::carrierBin(g, cells.carrier)) *
        static_cast<double>(phy::defaultOfdmAdvance(g)) / static_cast<double>(g.fft_size);
    CHECK(std::abs(moved_at(CellAperture::Receiver) - e * std::polar(1.0, turn)) <
          1e-3 * std::abs(e));
    std::size_t data_cells = 0;
    for (std::size_t i = 0; i < phy::dataSymbols(frame.tables.shape) * g.carriers; ++i)
        data_cells += frame.tables.roles[i] >= 0 ? 1 : 0;
    const DataCellPowers powers = dataCellPowers(frame.tables, rendered, frame.reference);
    const double rise = 2.0 * kError * kError / static_cast<double>(data_cells);
    CHECK_NEAR(powers.coherent, clean.coherent, 1e-3 * rise);
    CHECK_NEAR(powers.total - clean.total, rise, 1e-3 * rise);
}

// Spare cells (a partial last symbol's) are no data: changing one leaves both readings, to the
// float audio's rounding. Re-rounding the touched symbol moves them ~1e-9 whatever the tone's size
// (measured 0.1x to 100x, and the same for a tone added and taken off again); a leak of this tone
// into the readings would move them ~|5 - 3j|^2 / cells, about 1e-2.
ULTRA_TEST(aSpareCellIsNoData) {
    const OneLabelFrame frame = oneLabelFrame(0x5A);
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    const std::size_t symbols = phy::dataSymbols(frame.tables.shape);
    std::size_t spare = g.carriers;
    for (std::size_t c = 0; c < g.carriers && spare == g.carriers; ++c)
        if (frame.tables.roles[(symbols - 1) * g.carriers + c] == phy::kSpareCell) spare = c;
    CHECK(spare < g.carriers);
    if (spare == g.carriers) return;
    const DataCellPowers clean = dataCellPowers(frame.tables, frame.reference, frame.reference);
    std::vector<float> rendered(frame.reference);
    addToCell(g, rendered, symbols - 1, spare, {5.0, -3.0});
    const DataCellPowers powers = dataCellPowers(frame.tables, rendered, frame.reference);
    constexpr double kRounding = std::numeric_limits<float>::epsilon();
    CHECK_NEAR(powers.coherent, clean.coherent, kRounding * clean.coherent);
    CHECK_NEAR(powers.total, clean.total, kRounding * clean.total);
}

}  // namespace ultra::tx
