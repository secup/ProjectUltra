#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <utility>
#include <vector>

#include "base/bits.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "lts_search.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

double decibels(double ratio) {
    return 10.0 * std::log10(ratio);
}

// v1's hand-designed LTS reached 1.30 dB; the frozen table must be at least as good as 1.5 dB.
constexpr double kMaxLtsCrestDb = 1.5;

std::vector<std::uint8_t> randomAir(std::size_t bits, std::uint64_t seed) {
    sim::Random random(seed);
    std::vector<std::uint8_t> air((bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.uniform() * 256.0);
    return air;
}

}  // namespace

ULTRA_TEST(theGeometriesAreCentredOnTheirBins) {
    CHECK(symbolSamples(kWideOfdm) == 1152 && symbolSamples(kNarrowOfdm) == 2240);
    CHECK(centredAdvance(kWideOfdm) == 16 && defaultOfdmAdvance(kWideOfdm) == 24);
    CHECK(centredAdvance(kNarrowOfdm) == 48 && defaultOfdmAdvance(kNarrowOfdm) == 48);
    CHECK(carrierBin(kWideOfdm, 0) == 3 && carrierBin(kWideOfdm, 58) == 61);
    CHECK(carrierBin(kNarrowOfdm, 0) == 54 && carrierBin(kNarrowOfdm, 20) == 74);
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const double middle =
            static_cast<double>(carrierBin(g, (g.carriers - 1) / 2)) * carrierSpacingHz(g);
        CHECK_NEAR(middle, kChannelCentreHz, 1e-9);
    }
    CHECK_NEAR(static_cast<double>(carrierBin(kWideOfdm, 0)) * carrierSpacingHz(kWideOfdm), 140.625,
               1e-9);
    CHECK_NEAR(static_cast<double>(carrierBin(kNarrowOfdm, 20)) * carrierSpacingHz(kNarrowOfdm),
               1734.375, 1e-9);
}

namespace {

std::size_t pilotsIn(const OfdmShape& shape, std::size_t first, std::size_t carrier) {
    std::size_t pilots = 0;
    for (std::size_t s = first; s < first + shape.pilot_spacing; ++s)
        pilots += isPilot(shape, s, carrier) ? 1 : 0;
    return pilots;
}

std::size_t dataCellsIn(const OfdmShape& shape, std::size_t symbols) {
    std::size_t cells = 0;
    for (std::size_t s = 0; s < symbols; ++s)
        for (std::size_t c = 0; c < shape.geometry.carriers; ++c)
            cells += isPilot(shape, s, c) ? 0 : 1;
    return cells;
}

}  // namespace

// Every carrier carries exactly one pilot in any d consecutive data symbols.
// A pilot spacing of 0 has no grid and 1 leaves no data cell; a frame carries at least one bit.
ULTRA_TEST(aShapeNeedsACoherentModulationAPilotSpacingOfTwoAndABit) {
    const auto shape = [](std::size_t d, std::size_t bits) {
        return OfdmShape{.geometry = kWideOfdm,
                         .modulation = Modulation::Qpsk,
                         .pilot_spacing = d,
                         .air_bits = bits};
    };
    CHECK(!isValid(shape(0, 2592)));
    CHECK(!isValid(shape(1, 2592)));
    CHECK(!isValid(shape(2, 0)));
    CHECK(isValid(shape(2, 2592)));
    CHECK(isValid(shape(8, 1)));
    // A geometry without an LTS table.
    OfdmShape other = shape(8, 2592);
    other.geometry.carriers = 41;
    CHECK(!isValid(other));
    // The robust waveform's modulations are not OFDM's; every coherent one is.
    for (const Modulation m : {Modulation::Spread, Modulation::Dqpsk}) {
        OfdmShape robust = shape(8, 2592);
        robust.modulation = m;
        CHECK(!isValid(robust));
    }
    for (const Modulation m : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                               Modulation::Qam32, Modulation::Qam64}) {
        OfdmShape coherent = shape(8, 2592);
        coherent.modulation = m;
        CHECK(isValid(coherent));
    }
}

ULTRA_TEST(aNonstandardPrefixIsForMeasurementsOnly) {
    const auto production = ofdmShape(kWideOfdm, {5}, 2592);
    CHECK(production.has_value());
    if (!production) return;
    OfdmShape trial = *production;
    for (const std::size_t cp : {96U, 120U, 1024U}) {
        trial.geometry.cp_samples = cp;
        CHECK(canModulate(trial));
        CHECK(!isValid(trial));
        CHECK(!ofdmShape(trial.geometry, {5}, trial.air_bits));
        CHECK(frameSamples(trial) ==
              (kLtsSymbols + dataSymbols(*production)) * (kWideOfdm.fft_size + cp));
    }
    trial.geometry.cp_samples = kWideOfdm.fft_size + 1;
    CHECK(!canModulate(trial));
    trial.geometry.cp_samples = kDesignDelaySamples - 1;
    CHECK(!canModulate(trial));
    trial.geometry = kNarrowOfdm;
    ++trial.geometry.cp_samples;
    CHECK(!canModulate(trial));
}

// The largest spacing a shape accepts: data symbol 0's one pilot is carrier 0, carrier 1 is data
// (a rule summing carrier + d wrapped there and made carrier 1 a second pilot), so a wideband
// QPSK frame of 116 bits - 58 cells - fills one data symbol: 3 symbols with the LTS pair, not 4.
ULTRA_TEST(theLargestPilotSpacingDoesNotWrap) {
    const OfdmShape shape{.geometry = kWideOfdm,
                          .modulation = Modulation::Qpsk,
                          .pilot_spacing = std::numeric_limits<std::size_t>::max(),
                          .air_bits = 116};
    CHECK(isValid(shape));
    CHECK(isPilot(shape, 0, 0));
    CHECK(!isPilot(shape, 0, 1));
    CHECK(!isPilot(shape, 0, kWideOfdm.carriers - 1));
    // The next symbol moves the pilot to carrier 1.
    CHECK(isPilot(shape, 1, 1));
    CHECK(!isPilot(shape, 1, 0) && !isPilot(shape, 1, 2));
    CHECK(dataSymbols(shape) == 1);
    CHECK(frameSamples(shape) == 3 * symbolSamples(kWideOfdm));
    // Two bits more need the second symbol: the frame's arithmetic past the wrap.
    OfdmShape longer = shape;
    longer.air_bits = 118;
    CHECK(isValid(longer));
    CHECK(dataSymbols(longer) == 2);
    CHECK(frameSamples(longer) == 4 * symbolSamples(kWideOfdm));
}

ULTRA_TEST(everyCarrierHasOnePilotEveryDSymbols) {
    for (const std::size_t d : {std::size_t{5}, std::size_t{8}}) {
        const OfdmShape shape{.geometry = kWideOfdm,
                              .modulation = Modulation::Qpsk,
                              .pilot_spacing = d,
                              .air_bits = std::size_t{648} * 8};
        for (std::size_t first = 0; first < 3 * d; ++first)
            for (std::size_t carrier = 0; carrier < kWideOfdm.carriers; ++carrier)
                CHECK(pilotsIn(shape, first, carrier) == 1);
    }
}

// The data symbols hold the air bits, and one fewer would not.
ULTRA_TEST(aFrameHasTheFewestDataSymbolsThatHoldItsBits) {
    for (const Modulation modulation : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam32}) {
        const OfdmShape shape{.geometry = kWideOfdm,
                              .modulation = modulation,
                              .pilot_spacing = 8,
                              .air_bits = std::size_t{648} * 8};
        const auto bits = static_cast<std::size_t>(bitsPerSymbol(modulation));
        const std::size_t symbols = dataSymbols(shape);
        CHECK(dataCellsIn(shape, symbols) * bits >= shape.air_bits);
        CHECK(dataCellsIn(shape, symbols - 1) * bits < shape.air_bits);
        CHECK(frameSamples(shape) == (symbols + kLtsSymbols) * symbolSamples(kWideOfdm));
    }
}

// The frozen LTS table is low-crest and is its search's result: the recorded best start, rerun,
// reaches the table's crest (within 0.05 dB: another platform's floating point may end a round
// differently). When the two disagree the test prints the search's table to freeze.
ULTRA_TEST(theLtsTableIsItsSearchsLowCrestResult) {
    for (const auto& [g, start] : {std::pair{kWideOfdm, test::kWideBestStart},
                                   std::pair{kNarrowOfdm, test::kNarrowBestStart}}) {
        const double frozen = decibels(test::envelopeCrest(g, ltsCells(g)));
        const test::LtsSearchResult searched = test::searchLtsTurns(g, start, test::kLtsRounds);
        CHECK(frozen <= kMaxLtsCrestDb);
        CHECK(std::abs(frozen - searched.crest_db) <= 0.05);
        if (frozen <= kMaxLtsCrestDb && std::abs(frozen - searched.crest_db) <= 0.05) continue;
        std::printf("LTS search, %zu carriers, crest %.3f dB:", g.carriers, searched.crest_db);
        for (const std::uint16_t turn : searched.turns)
            std::printf(" %u,", static_cast<unsigned>(turn));
        std::printf("\n");
    }
}

namespace {

double meanPower(std::span<const float> audio) {
    double power = 0.0;
    for (const float x : audio)
        power += static_cast<double>(x) * x;
    return power / static_cast<double>(audio.size());
}

// The cell the modulator put at data symbol s, carrier c: a pilot or spare cell's known value, or
// the point the next air bits label (next_bit advances past them).
dsp::Complex sentCell(const OfdmTables& tables, std::span<const std::uint8_t> air, std::size_t s,
                      std::size_t c, std::size_t& next_bit) {
    const bool pilot = isPilot(tables.shape, s, c);
    if (pilot || next_bit >= tables.shape.air_bits)
        return knownCell(tables.constellation, s, c, pilot);
    // A partial last cell's bits past the air bits are 0, and are not read.
    std::size_t label = 0;
    for (std::size_t b = 0; b < tables.constellation.bits; ++b, ++next_bit) {
        const std::size_t bit =
            next_bit < tables.shape.air_bits ? static_cast<std::size_t>(bitOf(air, next_bit)) : 0;
        label = (label << 1U) | bit;
    }
    return tables.constellation.points[label];
}

// Symbol s of a frame read by one FFT, each carrier scaled back to its cell (a real cosine's bin
// holds half its analytic amplitude); cp_is_tail is cleared unless its CP is its own tail.
std::vector<dsp::Complex> readSymbol(const OfdmGeometry& g, std::span<const float> audio,
                                     std::size_t s, double scale, bool& cp_is_tail) {
    const std::size_t start = s * symbolSamples(g);
    std::vector<dsp::Complex> bins(g.fft_size);
    for (std::size_t n = 0; n < g.fft_size; ++n)
        bins[n] = audio[start + g.cp_samples + n];
    for (std::size_t n = 0; n < g.cp_samples; ++n)
        cp_is_tail = cp_is_tail && audio[start + n] == audio[start + g.fft_size + n];
    dsp::Fft(g.fft_size).forward(bins);
    std::vector<dsp::Complex> cells(g.carriers);
    for (std::size_t c = 0; c < g.carriers; ++c)
        cells[c] = bins[carrierBin(g, c)] * static_cast<float>(2.0 / scale);
    return cells;
}

// The largest distance from frame symbol s's read cells to the cells sent there.
float worstCellError(const OfdmTables& tables, std::span<const std::uint8_t> air, std::size_t s,
                     std::span<const dsp::Complex> read, std::size_t& next_bit) {
    float worst = 0.0F;
    for (std::size_t c = 0; c < read.size(); ++c) {
        const dsp::Complex sent =
            s < kLtsSymbols ? tables.lts[c] : sentCell(tables, air, s - kLtsSymbols, c, next_bit);
        worst = std::max(worst, std::abs(read[c] - sent));
    }
    return worst;
}

}  // namespace

// A noiseless frame read back by one FFT per symbol at its own grid: the LTS pair, then each data
// cell the point its air bits label, each pilot and spare cell its known value, each CP the
// symbol's own tail, at a mean power of rms^2.
ULTRA_TEST(aModulatedFrameReadsBackItsCells) {
    OfdmGeometry trial = kWideOfdm;
    trial.cp_samples = kDesignDelaySamples;
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm, trial}) {
        const OfdmTables tables = ofdmTables({.geometry = g,
                                              .modulation = Modulation::Qam16,
                                              .pilot_spacing = 8,
                                              .air_bits = std::size_t{648} * 4});
        const std::vector<std::uint8_t> air = randomAir(tables.shape.air_bits, g.carriers);
        constexpr double kRms = 0.1;
        std::vector<float> audio;
        ofdmModulate(tables, air, kRms, audio);
        CHECK(audio.size() == frameSamples(tables.shape));
        CHECK_NEAR(decibels(meanPower(audio) / (kRms * kRms)), 0.0, 0.3);
        const double scale = kRms * std::sqrt(2.0 / static_cast<double>(g.carriers)) *
                             static_cast<double>(g.fft_size);
        bool cp_is_tail = true;
        std::size_t next_bit = 0;
        for (std::size_t s = 0; s < kLtsSymbols + dataSymbols(tables.shape); ++s) {
            const std::vector<dsp::Complex> read = readSymbol(g, audio, s, scale, cp_is_tail);
            CHECK(worstCellError(tables, air, s, read, next_bit) < 1e-3F);
        }
        CHECK(cp_is_tail && next_bit == tables.shape.air_bits);
    }
}

}  // namespace ultra::phy
