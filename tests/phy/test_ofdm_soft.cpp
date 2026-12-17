#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <limits>
#include <span>
#include <vector>

#include "base/bits.hpp"
#include "check.hpp"
#include "ofdm_trial.hpp"
#include "phy/constellation.hpp"
#include "phy/ofdm.hpp"
#include "phy/ofdm_rx.hpp"
#include "phy/soft_bits.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

using test::Case;
using test::kOfdmCases;
using test::noiseReading;
using test::runTrial;
using test::Trial;

constexpr int kFrames = 10;

bool airBit(const std::vector<std::uint8_t>& air, std::size_t i) {
    return bitOf(air, i) != 0;
}

// Bit errors against what the soft bits expect: each bit's error probability 1 / (1 + e^|L|),
// summed; for the estimate and, as the reference, for the true channel.
struct BitTally {
    double errors = 0.0;
    double expected = 0.0;
    double bits = 0.0;
    double true_channel_errors = 0.0;
};

void tallyLlrs(std::span<const float> llrs, const std::vector<std::uint8_t>& air, double& errors,
               double* expected) {
    for (std::size_t i = 0; i < llrs.size(); ++i) {
        errors += (llrs[i] < 0.0F) != airBit(air, i) ? 1.0 : 0.0;
        if (expected != nullptr) expected[0] += 1.0 / (1.0 + std::exp(std::abs(llrs[i])));
    }
}

BitTally tallyFrames(const OfdmGeometry& g, const Case& c, Modulation modulation, double snr_db) {
    const OfdmTables tables = ofdmTables({.geometry = g,
                                          .modulation = modulation,
                                          .pilot_spacing = 8,
                                          .air_bits = std::size_t{648} * 4});
    const double tau = c.fading ? c.fading->delay_s * kSampleRateHz : 0.0;
    const double backoff = std::floor((static_cast<double>(g.cp_samples) - tau) / 2.0);
    const std::vector<std::complex<double>> factor = test::readFactor(tables, backoff);
    OfdmFrontEnd front_end(g);
    BitTally tally;
    std::vector<float> llrs(tables.shape.air_bits);
    for (int frame = 1; frame <= kFrames; ++frame) {
        const Trial trial =
            runTrial(tables, c, snr_db, backoff, 500 + static_cast<std::uint64_t>(frame));
        OfdmCells read;
        front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), read);
        const LtsReading lts = readLts(read, tables.lts, trial.grid.stride);
        const std::vector<double> noise(g.carriers, noiseReading(g, c, trial.noise_per_bin));
        ChannelEstimate estimate;
        CHECK(estimateChannel(
            tables, read,
            {.lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride},
            estimate));
        OfdmSoftCells soft;
        ofdmSoftCells(tables, read, estimate, {.per_carrier = noise}, soft);
        ofdmLlrs(tables, soft, llrs);
        tallyLlrs(llrs, trial.air, tally.errors, &tally.expected);
        // The reference: the true response times the read's own factor (no fit).
        ChannelEstimate truth = estimate;
        for (std::size_t i = 0; i < truth.h.size(); ++i) {
            truth.h[i] = dsp::Complex(factor[i % g.carriers] * trial.truth[i]);
            truth.error[i] = 0.0;
        }
        ofdmSoftCells(tables, read, truth, {.per_carrier = noise}, soft);
        ofdmLlrs(tables, soft, llrs);
        tallyLlrs(llrs, trial.air, tally.true_channel_errors, nullptr);
        tally.bits += static_cast<double>(llrs.size());
    }
    return tally;
}

// One channel: the bit errors within 15 % of what the soft bits expect, beyond three standard
// errors of the count.
void checkSoftBits(const OfdmGeometry& g, const Case& c, Modulation modulation, double snr_db) {
    const BitTally t = tallyFrames(g, c, modulation, snr_db);
    std::printf(
        "soft bits %zu carriers %-8s %4.1f dB: bit error rate %.4f, expected %.4f "
        "(%.2f); true channel %.4f\n",
        g.carriers, c.name, snr_db, t.errors / t.bits, t.expected / t.bits, t.errors / t.expected,
        t.true_channel_errors / t.bits);
    CHECK(std::abs(t.errors - t.expected) <= 0.15 * t.expected + 3.0 * std::sqrt(t.expected));
}

}  // namespace

// A partial last cell's bits past the air bits are 0: its LLRs are the points with those bits 0,
// marginalised; full cells are cellLlrs's.
ULTRA_TEST(thePartialCellLeavesOutThePointsItCannotCarry) {
    const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                          .modulation = Modulation::Qam32,
                                          .pilot_spacing = 8,
                                          .air_bits = 2592});
    const Constellation& k = tables.constellation;
    const std::size_t cells = (2592 + k.bits - 1) / k.bits;
    const std::size_t real = 2592 - (cells - 1) * k.bits;
    CHECK(real > 0 && real < k.bits);
    sim::Random random(3);
    OfdmSoftCells soft;
    for (std::size_t i = 0; i < cells; ++i)
        soft.cells.push_back({.z = dsp::Complex(3.0 * random.complexGaussian()),
                              .g = static_cast<float>(2.0 + random.uniform())});
    std::vector<float> llrs(2592);
    ofdmLlrs(tables, soft, llrs);
    std::vector<double> metric(k.points.size());
    std::vector<float> full(k.bits);
    cellLlrs(k, soft.cells[0], metric, full);
    for (std::size_t b = 0; b < k.bits; ++b)
        CHECK(llrs[b] == full[b]);
    // The last cell by brute force over the points whose pinned bits are 0.
    const CellStatistic& last = soft.cells.back();
    for (std::size_t b = 0; b < real; ++b) {
        double zero = -1e300;
        double one = -1e300;
        for (std::size_t h = 0; h < k.points.size(); ++h) {
            if ((k.labels[h] & ((std::size_t{1} << (k.bits - real)) - 1)) != 0) continue;
            const std::complex<double> s(k.points[h]);
            const double m =
                2.0 * (std::conj(s) * std::complex<double>(last.z)).real() - last.g * std::norm(s);
            double& side = (k.labels[h] >> (k.bits - 1 - b) & 1U) != 0 ? one : zero;
            side = logSumExp(side, m);
        }
        CHECK_NEAR(llrs[(cells - 1) * k.bits + b], zero - one, 1e-3);
    }
}

// Through the whole receiver (front end, LTS, channel estimate, soft bits) on every ITU channel
// and both geometries, 16QAM at 12 dB: the soft bits expect the bit errors they make. One channel
// per test, so their shards run them in parallel.
namespace {

// The frame's soft bits with `noise` as each carrier's: one per carrier, finite and not negative,
// and every LLR finite, not 0 and of the sent bit's sign.
void checkDecodesRight(const OfdmTables& tables, const OfdmCells& read, const LtsReading& lts,
                       const std::vector<double>& noise, const Trial& trial) {
    CHECK(noise.size() == tables.shape.geometry.carriers);
    CHECK(std::all_of(noise.begin(), noise.end(),
                      [](double n) { return std::isfinite(n) && n >= 0.0; }));
    ChannelEstimate estimate;
    CHECK(estimateChannel(
        tables, read,
        {.lts = &lts, .noise = noise, .prior = kOfdmCases[0].prior, .stride = trial.grid.stride},
        estimate));
    OfdmSoftCells soft;
    ofdmSoftCells(tables, read, estimate, {.per_carrier = noise}, soft);
    std::vector<float> llrs(tables.shape.air_bits);
    ofdmLlrs(tables, soft, llrs);
    std::size_t wrong = 0;
    std::size_t unusable = 0;
    for (std::size_t b = 0; b < llrs.size(); ++b) {
        unusable += std::isfinite(llrs[b]) && llrs[b] != 0.0F ? 0 : 1;
        wrong += (llrs[b] < 0.0F) != airBit(trial.air, b) ? 1 : 0;
    }
    CHECK(unusable == 0);
    CHECK(wrong == 0);
}

}  // namespace

// A digital loopback: no noise at all, heard at RX gains of -40, 0 and +10 dB on both geometries,
// with the noise the meter reads from the pair's own difference (float rounding's) and from that
// difference all 0 (digital silence, read as 0 on every carrier). The estimate and the soft bits
// floor it at the cells' rounding, a share of their power: every LLR finite and right.
ULTRA_TEST(aNoiselessFrameGivesFiniteSoftBitsThatAreRight) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = ofdmTables({.geometry = g,
                                              .modulation = Modulation::Qam64,
                                              .pilot_spacing = 8,
                                              .air_bits = std::size_t{648} * 4});
        Trial trial = runTrial(tables, kOfdmCases[0], std::numeric_limits<double>::infinity(),
                               std::floor(static_cast<double>(g.cp_samples) / 2.0), 7);
        const std::vector<dsp::Complex> heard = trial.analytic;
        for (const double gain_db : {-40.0, 0.0, 10.0}) {
            const auto gain = static_cast<float>(std::pow(10.0, gain_db / 20.0));
            for (std::size_t n = 0; n < heard.size(); ++n)
                trial.analytic[n] = gain * heard[n];
            OfdmFrontEnd front_end(g);
            OfdmCells read;
            front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape),
                           read);
            const LtsReading lts = readLts(read, tables.lts, trial.grid.stride);
            CHECK(lts.heard);
            // The pair's own reading (float rounding's), and the same pair's difference all 0.
            LtsReading silent = lts;
            silent.difference.assign(g.carriers, 0.0);
            for (const LtsReading& reading : {lts, silent})
                checkDecodesRight(tables, read, lts, noisePerCarrier(reading), trial);
        }
    }
}

// An LTS pair missing its first or its second symbol (digital silence where it was: a frame cut
// at its start, a symbol lost to the card) is not heard, on both geometries: no residual, no
// channel and no noise reading (the runner loses such a frame), while the other symbol is read.
ULTRA_TEST(anLtsPairMissingASymbolIsNotHeard) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = ofdmTables({.geometry = g,
                                              .modulation = Modulation::Qpsk,
                                              .pilot_spacing = 8,
                                              .air_bits = std::size_t{648} * 4});
        const Trial trial = runTrial(tables, kOfdmCases[0], 20.0,
                                     std::floor(static_cast<double>(g.cp_samples) / 2.0), 9);
        for (const std::size_t missing : {std::size_t{0}, std::size_t{1}}) {
            std::vector<dsp::Complex> analytic = trial.analytic;
            // The symbol's whole span, CP and body: no other symbol's window reaches into it.
            const double start =
                trial.grid.first + static_cast<double>(missing) * trial.grid.stride;
            const auto first = static_cast<std::size_t>(std::floor(start));
            const auto last = static_cast<std::size_t>(std::ceil(start + trial.grid.stride));
            std::fill(analytic.begin() + static_cast<std::ptrdiff_t>(first),
                      analytic.begin() + static_cast<std::ptrdiff_t>(last), dsp::Complex{});
            OfdmFrontEnd front_end(g);
            OfdmCells read;
            front_end.read(trial.grid, analytic, kLtsSymbols, read);
            CHECK(read.heard[missing] == 0 && read.heard[1 - missing] == 1);
            const LtsReading lts = readLts(read, tables.lts, trial.grid.stride);
            CHECK(!lts.heard);
            CHECK(noisePerCarrier(lts).empty());
        }
    }
}

// Inputs of another shape are refused where they are read: the LTS pair is not read from LTS cells
// of another count, cells whose y is not exactly their symbols' size, or a stride that is not
// finite and positive; and the soft cells of a frame whose y has one value more than its
// estimate's frame are all erasures (every LLR 0), where the same frame's own cells are not.
ULTRA_TEST(inputsOfAnotherShapeAreRefusedWhereTheyAreRead) {
    const OfdmGeometry& g = kWideOfdm;
    const OfdmTables tables = ofdmTables({.geometry = g,
                                          .modulation = Modulation::Qpsk,
                                          .pilot_spacing = 8,
                                          .air_bits = std::size_t{648} * 4});
    const Trial trial = runTrial(tables, kOfdmCases[0], 20.0,
                                 std::floor(static_cast<double>(g.cp_samples) / 2.0), 11);
    OfdmFrontEnd front_end(g);
    OfdmCells read;
    front_end.read(trial.grid, trial.analytic, kLtsSymbols + dataSymbols(tables.shape), read);
    const double stride = trial.grid.stride;
    const LtsReading lts = readLts(read, tables.lts, stride);
    CHECK(lts.heard);
    CHECK(!readLts(read, std::span(tables.lts).first(g.carriers - 1), stride).heard);
    OfdmCells longer = read;
    longer.y.push_back({});
    CHECK(!readLts(longer, tables.lts, stride).heard);
    for (const double bad : {0.0, -stride, std::numeric_limits<double>::quiet_NaN(),
                             std::numeric_limits<double>::infinity()})
        CHECK(!readLts(read, tables.lts, bad).heard);
    const std::vector<double> noise = noisePerCarrier(lts);
    ChannelEstimate estimate;
    CHECK(estimateChannel(
        tables, read, {.lts = &lts, .noise = noise, .prior = kOfdmCases[0].prior, .stride = stride},
        estimate));
    for (const OfdmCells* cells : {&read, &longer}) {
        OfdmSoftCells soft;
        ofdmSoftCells(tables, *cells, estimate, {.per_carrier = noise}, soft);
        std::vector<float> llrs(tables.shape.air_bits);
        ofdmLlrs(tables, soft, llrs);
        const bool erased =
            std::all_of(llrs.begin(), llrs.end(), [](float l) { return l == 0.0F; });
        CHECK(erased == (cells == &longer));
    }
}

// A heard frame whose estimate is no channel, no error and no noise, its cells not 0: every cell
// an erasure (v = 0), LLRs of exactly 0, on both geometries.
ULTRA_TEST(aHeardCellWithNoChannelAndNoNoiseIsAnErasure) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm}) {
        const OfdmTables tables = ofdmTables({.geometry = g,
                                              .modulation = Modulation::Qam16,
                                              .pilot_spacing = 8,
                                              .air_bits = std::size_t{648} * 4});
        const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
        OfdmCells read;
        read.carriers = g.carriers;
        read.y.assign(symbols * g.carriers, dsp::Complex(0.7F, -0.3F));
        read.heard.assign(symbols, 1);
        ChannelEstimate estimate;
        estimate.h.assign((symbols - kLtsSymbols) * g.carriers, {});
        estimate.error.assign(estimate.h.size(), 0.0);
        const std::vector<double> noise(g.carriers, 0.0);
        OfdmSoftCells soft;
        ofdmSoftCells(tables, read, estimate, {.per_carrier = noise}, soft);
        std::vector<float> llrs(tables.shape.air_bits, 1.0F);
        ofdmLlrs(tables, soft, llrs);
        std::size_t nonzero = 0;
        for (const float llr : llrs)
            nonzero += llr == 0.0F ? 0 : 1;
        CHECK(nonzero == 0);
    }
}

// Digital silence where a frame was expected: no channel and no noise. Its LTS pair is not heard,
// so there is no estimate (estimateChannel refuses the frame, the estimate empty), and the soft
// bits of no estimate are erasures: LLRs of exactly 0, never NaN.
ULTRA_TEST(aSilentFrameGivesErasures) {
    const OfdmTables tables = ofdmTables({.geometry = kWideOfdm,
                                          .modulation = Modulation::Qpsk,
                                          .pilot_spacing = 8,
                                          .air_bits = std::size_t{648} * 4});
    const std::size_t symbols = kLtsSymbols + dataSymbols(tables.shape);
    const std::vector<dsp::Complex> silence(symbols * symbolSamples(kWideOfdm) + 4096);
    const OfdmGridRead grid{.first = 1000.0,
                            .stride = static_cast<double>(symbolSamples(kWideOfdm)),
                            .cfo_hz = 0.0,
                            .backoff = 0.0};
    OfdmFrontEnd front_end(kWideOfdm);
    OfdmCells read;
    front_end.read(grid, silence, symbols, read);
    const LtsReading lts = readLts(read, tables.lts, grid.stride);
    const std::vector<double> noise(kWideOfdm.carriers, 0.0);
    ChannelEstimate estimate;
    CHECK(!lts.heard);
    CHECK(!estimateChannel(
        tables, read,
        {.lts = &lts, .noise = noise, .prior = kOfdmCases[0].prior, .stride = grid.stride},
        estimate));
    CHECK(estimate.h.empty() && estimate.error.empty());
    OfdmSoftCells soft;
    ofdmSoftCells(tables, read, estimate, {.per_carrier = noise}, soft);
    CHECK(!soft.cells.empty());
    std::vector<float> llrs(tables.shape.air_bits, 1.0F);
    ofdmLlrs(tables, soft, llrs);
    std::size_t nonzero = 0;
    for (const float llr : llrs)
        nonzero += llr == 0.0F ? 0 : 1;
    CHECK(nonzero == 0);
}

ULTRA_TEST(theSoftBitsPredictTheirErrorsOnAwgn) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        checkSoftBits(g, kOfdmCases[0], Modulation::Qam16, 12.0);
}

ULTRA_TEST(theSoftBitsPredictTheirErrorsOnItuGood) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        checkSoftBits(g, kOfdmCases[1], Modulation::Qam16, 12.0);
}

ULTRA_TEST(theSoftBitsPredictTheirErrorsOnItuModerate) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        checkSoftBits(g, kOfdmCases[2], Modulation::Qam16, 12.0);
}

ULTRA_TEST(theSoftBitsPredictTheirErrorsOnItuPoor) {
    for (const OfdmGeometry& g : {kWideOfdm, kNarrowOfdm})
        checkSoftBits(g, kOfdmCases[3], Modulation::Qam16, 12.0);
}

}  // namespace ultra::phy
