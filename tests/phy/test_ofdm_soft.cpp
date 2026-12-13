#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <vector>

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
    return ((air[i / 8] >> (7 - i % 8)) & 1U) != 0;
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
        estimateChannel(
            tables, read,
            {.lts = &lts, .noise = noise, .prior = c.prior, .stride = trial.grid.stride}, estimate);
        OfdmSoftCells soft;
        ofdmSoftCells(tables, read, estimate, {.per_carrier = noise}, soft);
        ofdmLlrs(tables, soft, llrs);
        tallyLlrs(llrs, trial.air, tally.errors, &tally.expected);
        // The reference: the true response, scaled and turned as the estimate reads it.
        std::complex<double> cross = 0.0;
        double power = 0.0;
        for (std::size_t i = 0; i < estimate.h.size(); ++i) {
            cross += std::complex<double>(estimate.h[i]) * std::conj(trial.truth[i]);
            power += std::norm(trial.truth[i]);
        }
        ChannelEstimate truth = estimate;
        for (std::size_t i = 0; i < truth.h.size(); ++i) {
            truth.h[i] = dsp::Complex(cross / power * trial.truth[i]);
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
