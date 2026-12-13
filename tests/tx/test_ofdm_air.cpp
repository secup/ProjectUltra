#include <complex>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sync/chirp.hpp"
#include "tx/band_filter.hpp"
#include "tx/ofdm_air.hpp"
#include "tx/ofdm_peak.hpp"

namespace ultra::tx {

namespace {

constexpr OfdmPeakControl kClip{.clip_ratio = 1.4, .iterations = 4, .unit_data_gain = true};

// A frame of `modulation` on `geometry`, its air bits a fixed pattern, as phy builds it.
struct BuiltFrame {
    phy::OfdmTables tables;
    std::vector<std::uint8_t> air;
    std::vector<float> samples;
};

BuiltFrame builtFrame(const phy::OfdmGeometry& geometry, Modulation modulation) {
    constexpr std::size_t kAirBits = std::size_t{8} * 300;
    BuiltFrame out{
        .tables = phy::ofdmTables({.geometry = geometry,
                                   .modulation = modulation,
                                   .pilot_spacing = geometry == phy::kNarrowOfdm ? 6U : 8U,
                                   .air_bits = kAirBits}),
        .air = std::vector<std::uint8_t>(kAirBits / 8),
        .samples = {}};
    for (std::size_t i = 0; i < out.air.size(); ++i)
        out.air[i] = static_cast<std::uint8_t>(i * 37U + 11U);
    phy::ofdmModulate(out.tables, out.air, 0.1, out.samples);
    return out;
}

}  // namespace

// tx.md, built exactly before the filter: the LTS pair untouched, every data symbol's CP its
// body's end, sample for sample, on both geometries.
ULTRA_TEST(peakControlLeavesTheLtsAndKeepsEveryCpCyclic) {
    for (const phy::OfdmGeometry& g : {phy::kWideOfdm, phy::kNarrowOfdm}) {
        const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
        const std::vector<float> out = controlOfdmPeaks(frame.tables, frame.samples, kClip);
        CHECK(out.size() == frame.samples.size());
        const std::size_t symbol = phy::symbolSamples(g);
        bool lts_same = true;
        for (std::size_t n = 0; n < phy::kLtsSymbols * symbol; ++n)
            lts_same = lts_same && out[n] == frame.samples[n];
        CHECK(lts_same);
        bool cyclic = true;
        bool changed = false;
        for (std::size_t s = phy::kLtsSymbols; s * symbol < out.size(); ++s) {
            const std::size_t start = s * symbol;
            for (std::size_t n = 0; n < g.cp_samples; ++n)
                cyclic = cyclic && out[start + n] == out[start + g.fft_size + n];
            changed = changed || out[start + g.cp_samples] != frame.samples[start + g.cp_samples];
        }
        CHECK(cyclic);
        CHECK(changed);  // the clip acted, so the checks above are not of an untouched frame
    }
}

// One data symbol of `out` against phy's: its known cells (pilots, spare cells) exact, its data
// cells' projection on what was sent 1 (one fit per symbol: tx.md).
namespace {

void checkSymbolCells(const BuiltFrame& frame, const std::vector<float>& out, std::size_t d) {
    const phy::OfdmGeometry& g = frame.tables.shape.geometry;
    const auto x = symbolCells(g, frame.samples, phy::kLtsSymbols + d);
    const auto y = symbolCells(g, out, phy::kLtsSymbols + d);
    std::complex<double> cross;
    double power = 0.0;
    bool known_exact = true;
    for (std::size_t c = 0; c < g.carriers; ++c) {
        const std::complex<double> xc(x[c].real(), x[c].imag());
        const std::complex<double> yc(y[c].real(), y[c].imag());
        if (frame.tables.roles[d * g.carriers + c] < 0) {
            known_exact = known_exact && std::abs(yc - xc) < 1e-4 * std::abs(xc);
            continue;
        }
        cross += yc * std::conj(xc);
        power += std::norm(xc);
    }
    CHECK(known_exact);
    CHECK(std::abs(cross / power - 1.0) < 1e-4);
}

}  // namespace

ULTRA_TEST(peakControlKeepsPilotsExactAndUnitDataGainPerSymbol) {
    const BuiltFrame frame = builtFrame(phy::kWideOfdm, Modulation::Qpsk);
    const std::vector<float> out = controlOfdmPeaks(frame.tables, frame.samples, kClip);
    for (std::size_t d = 0, symbols = phy::dataSymbols(frame.tables.shape); d < symbols; ++d)
        checkSymbolCells(frame, out, d);
}

// The key-down's analytic peak is the PEP, across both joins; the chirp's plateau sits there too,
// within the filter's ripple.
ULTRA_TEST(aKeyDownPeaksAtThePepWithItsChirp) {
    const phy::OfdmGeometry& g = phy::kWideOfdm;
    const BuiltFrame frame = builtFrame(g, Modulation::Qam16);
    const std::optional<std::vector<float>> taps = bandFilterTaps(ofdmBand(g, ofdmChirp(g)));
    CHECK(taps.has_value());
    if (!taps) return;
    constexpr double kPep = 0.5;
    for (const sync::ChirpOrder order : {sync::ChirpOrder::UpDown, sync::ChirpOrder::DownUp}) {
        const OfdmKeyDown key_down = ofdmKeyDown(frame.tables, frame.air, order,
                                                 {.peak = kPep, .control = kClip, .taps = *taps});
        CHECK_NEAR(envelopePeak(key_down.samples), kPep, 1e-6);
        CHECK(key_down.frame_start > key_down.chirp_start);
        CHECK(key_down.frame_samples == frame.samples.size());
        CHECK_NEAR(key_down.chirp_amplitude, 1.0, 0.01);
    }
}

}  // namespace ultra::tx
