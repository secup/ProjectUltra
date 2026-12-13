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

// The LTS tables: three phases each end, and a hash of every phase, in turns of 1/65536.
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

// The pilot spacing of each geometry (the wire's), and a 2592-cell QPSK frame's length at pilot
// spacings 5 and 8 on both geometries and 6 at 500 Hz (two LTS symbols
// and the data symbols, each FFT + CP samples).
ULTRA_TEST(theFrameLengthsArePinned) {
    for (const Rung& rung : kRungs) {
        if (rung.waveform != Waveform::Ofdm) continue;
        CHECK(pilotSpacing(kWideOfdm, rung) == 8 && pilotSpacing(kNarrowOfdm, rung) == 6);
        const OfdmShape shape = ofdmShape(kNarrowOfdm, rung, 648);
        CHECK(shape.modulation == rung.modulation && shape.pilot_spacing == 6 &&
              shape.air_bits == 648 && isValid(shape));
    }
    static_assert(pilotSpacing(kWideOfdm, kRungs[4]) == 8);
    struct Length {
        OfdmGeometry geometry;
        std::size_t spacing;
        std::size_t data_symbols;
        std::size_t samples;
    };
    constexpr std::array<Length, 5> kLengths{{{kWideOfdm, 5, 55, 63840},
                                              {kWideOfdm, 8, 51, 59360},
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

// 32QAM, 8 air bits 0xB3 = 10110 011(00): the first two data cells (carriers 1 and 2 of the first
// data symbol; carrier 0 is its pilot) carry labels 22 and 12, the second's last two bits pinned 0.
ULTRA_TEST(thirtyTwoQamTakesItsLabelsMsbFirst) {
    const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                          .modulation = Modulation::Qam32,
                                          .pilot_spacing = 8,
                                          .air_bits = 8});
    const std::array<std::uint8_t, 1> air{0xB3};
    std::vector<float> audio;
    ofdmModulate(tables, air, 0.1, audio);
    CHECK(isPilot(tables.shape, 0, 0) && !isPilot(tables.shape, 0, 1) &&
          !isPilot(tables.shape, 0, 2));
    const std::array<std::size_t, 2> labels{22, 12};
    for (std::size_t i = 0; i < labels.size(); ++i) {
        const std::complex<double> cell = readCell(kWideOfdm, audio, kLtsSymbols, i + 1, 0.1);
        std::size_t point = 0;
        while (tables.constellation.labels[point] != labels[i])
            ++point;
        CHECK(std::abs(cell - std::complex<double>(tables.constellation.points[point])) < 1e-4);
    }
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

// A modulated QPSK frame of 64 air bits (0x0123456789ABCDEF) at RMS 0.1: six samples each geometry,
// within 1e-5 (a hundred-thousandth of the RMS; rounding differs across platforms' FFTs).
ULTRA_TEST(aModulatedFrameIsPinned) {
    struct Golden {
        OfdmGeometry geometry;
        std::size_t length;
        std::array<std::size_t, 6> at;
        std::array<double, 6> value;
    };
    constexpr std::array<Golden, 2> kGolden{
        {{kWideOfdm,
          3360,
          {0, 1, 100, 1127, 1680, 3359},
          {-0.131364226, -0.127830237, 0.103357568, -0.121763915, -0.0957139209, -0.0724706203}},
         {kNarrowOfdm,
          8960,
          {0, 1, 100, 2247, 4480, 8959},
          {-0.00306456094, 0.0239353739, -0.014557451, 0.144725963, 0.0207478236, 0.194947153}}}};
    const std::array<std::uint8_t, 8> air{0x01, 0x23, 0x45, 0x67, 0x89, 0xAB, 0xCD, 0xEF};
    for (const Golden& golden : kGolden) {
        const OfdmTables tables = ofdmTables({.geometry = golden.geometry,
                                              .modulation = Modulation::Qpsk,
                                              .pilot_spacing = 8,
                                              .air_bits = 64});
        std::vector<float> audio;
        ofdmModulate(tables, air, 0.1, audio);
        CHECK(audio.size() == golden.length);
        for (std::size_t i = 0; i < golden.at.size(); ++i)
            CHECK(std::abs(static_cast<double>(audio[golden.at[i]]) - golden.value[i]) < 1e-5);
    }
}

}  // namespace ultra::phy
