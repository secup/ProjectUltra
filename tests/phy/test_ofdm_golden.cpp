// Golden vectors: both ends must build identical OFDM frames on every platform, so the frame's
// fixed parts are pinned to literal values here, independent of the code that makes them.

#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"

namespace ultra::phy {

namespace {

// Carrier c of symbol s of a modulated frame, by a direct DFT of its window, scaled back to the
// cell (a real cosine's bin holds half its analytic amplitude).
std::complex<double> readCell(const OfdmGeometry& g, std::span<const float> audio, std::size_t s,
                              std::size_t c, double rms) {
    const std::size_t start = s * symbolSamples(g) + g.cp_samples;
    const auto bin = static_cast<double>(carrierBin(g, c));
    std::complex<double> sum = 0.0;
    for (std::size_t n = 0; n < g.fft_size; ++n)
        sum += static_cast<double>(audio[start + n]) *
               std::polar(1.0, -2.0 * std::numbers::pi * bin * static_cast<double>(n) /
                                   static_cast<double>(g.fft_size));
    const double scale =
        rms * std::sqrt(2.0 / static_cast<double>(g.carriers)) * static_cast<double>(g.fft_size);
    return 2.0 * sum / scale;
}

// The LTS's turns of 1/65536, read back from its cells.
std::vector<std::uint32_t> ltsTurns(const OfdmGeometry& g) {
    std::vector<std::uint32_t> turns;
    for (const dsp::Complex cell : ltsCells(g)) {
        const double angle =
            std::atan2(static_cast<double>(cell.imag()), static_cast<double>(cell.real()));
        turns.push_back(static_cast<std::uint32_t>(
                            std::lround(angle / (2.0 * std::numbers::pi) * 65536.0 + 65536.0)) %
                        65536U);
    }
    return turns;
}

std::uint64_t fnv1a(std::span<const std::uint32_t> values) {
    std::uint64_t hash = 0xcbf29ce484222325ULL;
    for (const std::uint32_t v : values) {
        for (int byte = 0; byte < 4; ++byte) {
            hash ^= (v >> (8U * static_cast<unsigned>(byte))) & 0xFFU;
            hash *= 0x100000001b3ULL;
        }
    }
    return hash;
}

}  // namespace

// The LTS tables: the first three phases and the last of each, and a hash of all, in turns of
// 1/65536.
ULTRA_TEST(theLtsPhasesArePinned) {
    const std::vector<std::uint32_t> wide = ltsTurns(kWideOfdm);
    CHECK(wide.size() == 59 && wide[0] == 57166 && wide[1] == 1426 && wide[2] == 4710 &&
          wide.back() == 24952);
    CHECK(fnv1a(wide) == 0x43e594e611145d31ULL);
    const std::vector<std::uint32_t> narrow = ltsTurns(kNarrowOfdm);
    CHECK(narrow.size() == 21 && narrow[0] == 45519 && narrow[1] == 52097 && narrow[2] == 61408 &&
          narrow.back() == 47725);
    CHECK(fnv1a(narrow) == 0x9620c68670224accULL);
}

// A rung's frame comes only from ofdmShape, checked in every build: the robust rungs (1-3), codes
// the catalog does not hold, a geometry that is neither of the two, no air bits and more than
// kMaxOfdmAirBits are refused; every OFDM rung's shape has its modulation and the geometry's d.
ULTRA_TEST(aFramesShapeIsChecked) {
    for (const int code : {0, 1, 2, 3, 14, 31, 255})
        CHECK(!ofdmShape(kWideOfdm, RungCode{static_cast<std::uint8_t>(code)}, 5184));
    for (const OfdmGeometry& malformed :
         {OfdmGeometry{.fft_size = 1024, .cp_samples = kWideOfdm.cp_samples, .carriers = 41},
          OfdmGeometry{.fft_size = 512, .cp_samples = kWideOfdm.cp_samples, .carriers = 59},
          OfdmGeometry{.fft_size = 1024, .cp_samples = 96, .carriers = 59},
          OfdmGeometry{.fft_size = 1024, .cp_samples = 0, .carriers = 59},
          OfdmGeometry{.fft_size = 1024, .cp_samples = kWideOfdm.cp_samples, .carriers = 0}})
        CHECK(!ofdmShape(malformed, RungCode{5}, 5184));
    CHECK(!ofdmShape(kWideOfdm, RungCode{5}, 0));
    CHECK(!ofdmShape(kNarrowOfdm, RungCode{5}, kMaxOfdmAirBits + 1));
    CHECK(ofdmShape(kNarrowOfdm, RungCode{4}, kMaxOfdmAirBits).has_value());
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
            const std::optional<OfdmShape> shape = ofdmShape(g, rung.code, 648);
            CHECK(shape && shape->geometry == g && shape->modulation == rung.modulation &&
                  shape->pilot_spacing == (g == kWideOfdm ? 8U : 6U) && shape->air_bits == 648);
        }
    }
    static_assert(pilotSpacing(kWideOfdm, kRungs[4]) == 8 &&
                  pilotSpacing(kNarrowOfdm, kRungs[4]) == 6);
}

// Every OFDM rung's frame of 2592 cells, on both geometries, appends exactly frameSamples to a
// buffer that already holds audio.
ULTRA_TEST(aFrameAppendsTheSamplesItsShapeSays) {
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        const std::size_t air_bits =
            2592 * static_cast<std::size_t>(bitsPerSymbol(rung.modulation));
        for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
            const std::optional<OfdmShape> shape = ofdmShape(g, rung.code, air_bits);
            CHECK(shape.has_value());
            if (!shape) continue;
            const std::vector<std::uint8_t> air(air_bits / 8, 0x5A);
            std::vector<float> audio(123, 0.25F);
            ofdmModulate(ofdmTables(*shape), air, 0.1, audio);
            CHECK(audio.size() == 123 + frameSamples(*shape));
        }
    }
}

// A 2592-cell QPSK frame's length: through ofdmShape (QPSK R1/2: 61,056 samples wideband at
// d = 8, 338,240 at 500 Hz at d = 6), and at spacings 5, 6 and 8 to pin dataSymbols' count (two
// LTS symbols and the data symbols, each FFT + CP samples).
ULTRA_TEST(theFrameLengthsArePinned) {
    const std::optional<OfdmShape> wide = ofdmShape(kWideOfdm, RungCode{5}, 5184);
    const std::optional<OfdmShape> narrow = ofdmShape(kNarrowOfdm, RungCode{5}, 5184);
    CHECK(wide && frameSamples(*wide) == 61056);
    CHECK(narrow && frameSamples(*narrow) == 338240);
    struct Length {
        OfdmGeometry geometry;
        std::size_t spacing;
        std::size_t data_symbols;
        std::size_t samples;
    };
    constexpr std::array<Length, 5> kLengths{{{kWideOfdm, 5, 55, 65664},
                                              {kWideOfdm, 8, 51, 61056},
                                              {kNarrowOfdm, 5, 155, 351680},
                                              {kNarrowOfdm, 6, 149, 338240},
                                              {kNarrowOfdm, 8, 142, 322560}}};
    for (const Length& l : kLengths) {
        const OfdmShape shape{.geometry = l.geometry,
                              .modulation = Modulation::Qpsk,
                              .pilot_spacing = l.spacing,
                              .air_bits = 5184};
        CHECK(dataSymbols(shape) == l.data_symbols);
        CHECK(frameSamples(shape) == l.samples);
    }
}

// 32QAM (8 x 4 levels, unit 1 / sqrt(26)), 8 air bits 0xB3 = 10110 011(00): the first two data
// cells (carriers 1 and 2, bins 4 and 5, of the first data symbol; carrier 0 is its pilot) are
// labels 22 = (5 + 3i) / sqrt(26) and 12 = (-3 - 3i) / sqrt(26), the second's last two bits
// pinned 0.
ULTRA_TEST(thirtyTwoQamTakesItsLabelsMsbFirst) {
    const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                          .modulation = Modulation::Qam32,
                                          .pilot_spacing = 8,
                                          .air_bits = 8});
    const std::array<std::uint8_t, 1> air{0xB3};
    std::vector<float> audio;
    ofdmModulate(tables, air, 0.1, audio);
    CHECK(audio.size() == frameSamples(tables.shape));
    if (audio.size() != frameSamples(tables.shape)) return;
    CHECK(carrierBin(kWideOfdm, 1) == 4 && carrierBin(kWideOfdm, 2) == 5);
    CHECK(isPilot(tables.shape, 0, 0) && !isPilot(tables.shape, 0, 1) &&
          !isPilot(tables.shape, 0, 2));
    const double unit = 1.0 / std::sqrt(26.0);
    const std::array<std::complex<double>, 2> expected{std::complex<double>(5.0, 3.0) * unit,
                                                       std::complex<double>(-3.0, -3.0) * unit};
    for (std::size_t i = 0; i < expected.size(); ++i)
        CHECK(std::abs(readCell(kWideOfdm, audio, kLtsSymbols, i + 1, 0.1) - expected[i]) < 1e-4);
}

// The label cursor: 32QAM's 8 air bits fill two cells and leave the cursor at 10, the second
// cell's last two bits pinned 0, so 8 bits 0xB3 and 10 bits 0xB3 00 make the same frame (the
// third data cell a spare one in both).
ULTRA_TEST(aPartialLabelEndsTheCursorAtItsCell) {
    const auto frame = [](std::size_t air_bits, std::span<const std::uint8_t> air) {
        const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                              .modulation = Modulation::Qam32,
                                              .pilot_spacing = 8,
                                              .air_bits = air_bits});
        std::vector<float> audio;
        ofdmModulate(tables, air, 0.1, audio);
        return audio;
    };
    const std::array<std::uint8_t, 1> eight{0xB3};
    const std::array<std::uint8_t, 2> ten{0xB3, 0x00};
    CHECK(frame(8, eight) == frame(10, ten));
}

// A QPSK R1/2 frame of 64 air bits (0x0123456789ABCDEF) at RMS 0.1 through ofdmShape (wideband
// d = 8, 500 Hz d = 6): samples within 1e-5 (a hundred-thousandth of the RMS; rounding differs
// across platforms' FFTs). The wideband values are direct sums of the 59 modulated cosines
// at the specified indices. The 500 Hz values agree with an independent sum within 4e-9.
ULTRA_TEST(aModulatedFrameIsPinned) {
    struct Golden {
        OfdmGeometry geometry;
        std::size_t length;
        std::array<std::size_t, 8> at;
        std::array<double, 8> value;
    };
    constexpr std::array<Golden, 2> kGolden{
        {{kWideOfdm,
          3456,
          {0, 1, 128, 1159, 1728, 2304, 3096, 3455},
          {-0.0649816585, -0.0716959981, 0.0459421022, -0.112470124, 0.141148348, 0.0466829631,
           -0.146758338, -0.0724706175}},
         {kNarrowOfdm,
          8960,
          {0, 1, 100, 2247, 4480, 4672, 6912, 8959},
          {-0.00306456094, 0.0239353739, -0.014557451, 0.144725963, 0.00364475511, -0.152752519,
           0.0729534179, 0.0876041055}}}};
    const std::array<std::uint8_t, 8> air{0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF};
    for (const Golden& golden : kGolden) {
        const std::optional<OfdmShape> shape = ofdmShape(golden.geometry, RungCode{5}, 64);
        CHECK(shape.has_value());
        if (!shape) continue;
        std::vector<float> audio;
        ofdmModulate(ofdmTables(*shape), air, 0.1, audio);
        CHECK(audio.size() == golden.length);
        if (audio.size() != golden.length) continue;
        for (std::size_t i = 0; i < golden.at.size(); ++i)
            CHECK(std::abs(static_cast<double>(audio[golden.at[i]]) - golden.value[i]) < 1e-5);
    }
}

// The 500 Hz frame's known cells at d = 6 (the frame above): data symbol 0's pilots on carriers 0
// and 6 are -1 and +1, data symbol 1's on carrier 19 is -1, and its spare cells past the 32 data
// cells, carriers 18 and 20, are QPSK label 3, (1 + i) / sqrt(2).
ULTRA_TEST(theNarrowFramesKnownCellsArePinned) {
    const std::optional<OfdmShape> checked = ofdmShape(kNarrowOfdm, RungCode{5}, 64);
    CHECK(checked.has_value());
    if (!checked) return;
    const OfdmShape shape = *checked;
    const std::array<std::uint8_t, 8> air{0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF};
    std::vector<float> audio;
    ofdmModulate(ofdmTables(shape), air, 0.1, audio);
    CHECK(audio.size() == frameSamples(shape));
    if (audio.size() != frameSamples(shape)) return;
    struct Known {
        std::size_t data_symbol;
        std::size_t carrier;
        bool pilot;
        std::complex<double> value;
    };
    const double half = std::sqrt(0.5);
    const std::array<Known, 5> known{{{0, 0, true, {-1.0, 0.0}},
                                      {0, 6, true, {1.0, 0.0}},
                                      {1, 19, true, {-1.0, 0.0}},
                                      {1, 18, false, {half, half}},
                                      {1, 20, false, {half, half}}}};
    for (const Known& k : known) {
        CHECK(isPilot(shape, k.data_symbol, k.carrier) == k.pilot);
        CHECK(std::abs(readCell(kNarrowOfdm, audio, kLtsSymbols + k.data_symbol, k.carrier, 0.1) -
                       k.value) < 1e-4);
    }
}

}  // namespace ultra::phy
