#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "base/splitmix64.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dpsk_trial.hpp"
#include "phy/dpsk.hpp"
#include "phy/robust.hpp"

namespace ultra::phy {

namespace {

// The DATA frame's air bits.
constexpr std::size_t kAirBits = 1920;
constexpr double kAmplitude = test::kDpskTrialAmplitude;
constexpr auto kSymbolSamples = static_cast<double>(kRobustSymbolSamples);

std::vector<std::uint8_t> randomBits(std::size_t count, std::uint64_t seed) {
    std::vector<std::uint8_t> bits(count);
    for (std::uint8_t& bit : bits)
        bit = static_cast<std::uint8_t>(splitmix64Next(seed) >> 63);
    return bits;
}

// Information per coded bit of soft bits given the bits sent, 1 - E[log2(1 + e^(-sL))] (s = +1
// for a 0), and its standard error over the bits.
struct Information {
    double mean = 0.0;
    double standard_error = 0.0;
};

// Frames of random bits at a cell SINR, the matched read's (dpsk_trial.hpp).
Information measured(Modulation modulation, double cell_sinr, std::size_t frames,
                     std::uint64_t seed) {
    double sum = 0.0;
    double sum_squares = 0.0;
    for (std::size_t f = 0; f < frames; ++f) {
        const std::vector<std::uint8_t> bits = randomBits(kAirBits, seed + f);
        const std::vector<float> llrs = test::dpskTrial(modulation, bits, cell_sinr, seed + f);
        for (std::size_t b = 0; b < kAirBits; ++b) {
            const double margin = bits[b] == 0 ? llrs[b] : -llrs[b];
            const double term =
                1.0 - (std::max(-margin, 0.0) + std::log1p(std::exp(-std::abs(margin)))) /
                          std::numbers::ln2;
            sum += term;
            sum_squares += term * term;
        }
    }
    const auto count = static_cast<double>(frames * kAirBits);
    const double mean = sum / count;
    return {.mean = mean,
            .standard_error = std::sqrt(std::max(sum_squares / count - mean * mean, 0.0) / count)};
}

}  // namespace

// A constant envelope declares no clip-rule inputs; DPSK, whose carriers sum, does.
ULTRA_TEST(onlyDpskDeclaresAShapedEnvelope) {
    CHECK(!robustModem(Modulation::Fsk16).shaped);
    CHECK(robustModem(Modulation::Dbpsk).shaped);
    CHECK(robustModem(Modulation::Dqpsk).shaped);
}

// The matched read of a clean DPSK frame is every symbol's carrier bins: each reads A N / 2, at
// its carrier's frequency, and a DBPSK carrier's step between two symbols is the bit it carries
// (0: no turn).
ULTRA_TEST(theMatchedReadIsEachSymbolsCarrierBins) {
    const std::optional<ShapedEnvelope>& declared = robustModem(Modulation::Dbpsk).shaped;
    CHECK(declared.has_value());
    if (!declared) return;
    const ShapedEnvelope& shaped = *declared;
    constexpr std::size_t kBits = 648;
    const std::vector<std::uint8_t> bits = randomBits(kBits, 31);
    std::vector<float> audio;
    dpskModulate(Modulation::Dbpsk, bits, kAmplitude, audio);
    const std::size_t cells = shaped.matched_cells(kBits);
    CHECK(cells == (kBits / kDpskCarriers + 1) * kDpskCarriers);
    std::vector<dsp::Complex> read(cells);
    shaped.matched_read(audio, kBits, read);
    std::vector<double> hz(cells);
    shaped.cell_hz(kBits, hz);
    const double expected = kAmplitude * kSymbolSamples / 2.0;
    for (std::size_t cell = 0; cell < cells; ++cell) {
        const std::size_t carrier = cell % kDpskCarriers;
        CHECK(std::abs(std::abs(read[cell]) - expected) <= 1e-3 * expected);
        CHECK(hz[cell] == dpskCarrierHz(carrier));
        if (cell < kDpskCarriers) continue;
        const std::complex<float> step = read[cell] * std::conj(read[cell - kDpskCarriers]);
        CHECK((step.real() < 0.0F) == (bits[cell - kDpskCarriers] == 1));
    }
}

// The curve is information: 0 without signal, rising, at most one bit.
ULTRA_TEST(theDpskBitInformationRisesToOneBit) {
    for (const Modulation m : {Modulation::Dbpsk, Modulation::Dqpsk}) {
        const std::optional<ShapedEnvelope>& shaped = robustModem(m).shaped;
        CHECK(shaped.has_value());
        if (!shaped) continue;
        const auto information = shaped->bit_information;
        CHECK(information(0.0) == 0.0);
        double last = 0.0;
        for (int quarter_db = -120; quarter_db <= 160; ++quarter_db) {
            const double now = information(powerRatioFromDb(0.25 * quarter_db));
            CHECK(now >= last && now <= 1.0);
            last = now;
        }
        CHECK(last > 0.99);
    }
}

// The tabulated curve is the one-pass demapper's: measured again at every fifth point, on other
// frames, it agrees within four standard errors and the table's own (under 0.002).
ULTRA_TEST(theDpskBitInformationIsTheOnePassDemappers) {
    for (const Modulation m : {Modulation::Dbpsk, Modulation::Dqpsk}) {
        const std::optional<ShapedEnvelope>& shaped = robustModem(m).shaped;
        CHECK(shaped.has_value());
        if (!shaped) continue;
        const auto information = shaped->bit_information;
        for (int db = -10; db <= 25; db += 5) {
            const double sinr = powerRatioFromDb(db);
            const Information again =
                measured(m, sinr, 8, 90000 + 100 * static_cast<std::uint64_t>(db + 20));
            CHECK(std::abs(again.mean - information(sinr)) <= 4.0 * again.standard_error + 0.008);
        }
    }
}

}  // namespace ultra::phy
