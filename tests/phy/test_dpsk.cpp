#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "phy/dpsk.hpp"
#include "phy/soft_bits.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

// Each carrier's amplitude: eight of them stay well below the receiver's full scale with the
// noise of these tests.
constexpr double kCarrierAmplitude = 0.002;
constexpr std::size_t kLead = 4800;
constexpr std::size_t kSymbols = 81;  // a short control frame in DBPSK: 648 air bits

struct Frame {
    std::vector<std::uint8_t> bits;
    std::vector<dsp::Complex> analytic;
    SymbolGrid grid;
};

// A frame at a per-carrier Es/N0 through the simulated air. A carrier of amplitude A in a
// 1024-sample symbol against real white noise of deviation sigma: Es/N0 = 256 A^2 / sigma^2.
Frame receive(Modulation modulation, double es_n0_db, std::uint64_t seed) {
    sim::Random random(seed);
    Frame frame;
    for (std::size_t n = 0; n < dpskBitsPerSymbol(modulation) * kSymbols; ++n)
        frame.bits.push_back(random.uniform() < 0.5 ? 0 : 1);
    std::vector<float> audio(kLead, 0.0f);
    dpskModulate(modulation, frame.bits, kCarrierAmplitude, audio);
    audio.resize(audio.size() + kLead, 0.0f);
    const double sigma = 16.0 * kCarrierAmplitude / std::sqrt(powerRatioFromDb(es_n0_db));
    sim::PathConfig path_config;
    path_config.dial_offset_hz = 7.0;
    test::Received received = test::throughChannel(audio, path_config, sigma, random);
    frame.analytic = std::move(received.analytic);
    frame.grid = {.first = static_cast<double>(kLead) + received.delay,
                  .stride = static_cast<double>(kRobustSymbolSamples),
                  .count = kSymbols + 1};
    return frame;
}

struct Score {
    double error_rate;
    double predicted_rate;  // what the soft bits say their own error rate is
    FrameQuality quality;   // the last frame's
};

Score score(Modulation modulation, double es_n0_db, int frames, double cfo_error_hz = 0.0,
            ResidualCfo residual = ResidualCfo::Significant) {
    long errors = 0;
    long bits = 0;
    double predicted = 0.0;
    FrameQuality quality{};
    DpskDemodulator demodulator(modulation);
    for (int seed = 1; seed <= frames; ++seed) {
        const Frame frame = receive(modulation, es_n0_db, static_cast<std::uint64_t>(seed));
        std::vector<float> llrs(frame.bits.size());
        quality =
            demodulator.demodulate(frame.analytic, frame.grid, 7.0 + cfo_error_hz, llrs, residual);
        for (std::size_t n = 0; n < llrs.size(); ++n) {
            errors += (llrs[n] < 0.0f) != (frame.bits[n] == 1) ? 1 : 0;
            predicted += 1.0 / (1.0 + std::exp(std::abs(static_cast<double>(llrs[n]))));
            ++bits;
        }
    }
    return {.error_rate = static_cast<double>(errors) / static_cast<double>(bits),
            .predicted_rate = predicted / static_cast<double>(bits),
            .quality = quality};
}

// Marcum's Q1(a, b) by integrating the Rician density from b.
double marcumQ1(double a, double b) {
    constexpr double kStep = 1e-3;
    auto density = [a](double x) {
        return x * std::exp(logBesselI0(a * x) - (x * x + a * a) / 2.0);
    };
    double sum = 0.0;
    for (int n = 0; n < 40000; ++n) {
        const double x = b + kStep * n;
        sum += 0.5 * kStep * (density(x) + density(x + kStep));
    }
    return sum;
}

// Differential detection of Gray-coded DQPSK (Proakis, Digital Communications, 5.2.8).
double dqpskBitErrorRate(double eb_n0) {
    const double a = std::sqrt(2.0 * eb_n0 * (1.0 - 1.0 / std::sqrt(2.0)));
    const double b = std::sqrt(2.0 * eb_n0 * (1.0 + 1.0 / std::sqrt(2.0)));
    return marcumQ1(a, b) - 0.5 * std::exp(logBesselI0(a * b) - (a * a + b * b) / 2.0);
}

}  // namespace

ULTRA_TEST(dpskCarriersSitOnTheirBins) {
    CHECK_NEAR(dpskCarrierHz(0), 515.625, 1e-9);
    CHECK_NEAR(dpskCarrierHz(7), 2484.375, 1e-9);
    CHECK(dpskBitsPerSymbol(Modulation::Dbpsk) == 8);
    CHECK(dpskBitsPerSymbol(Modulation::Dqpsk) == 16);
}

ULTRA_TEST(dbpskMeetsTheory) {
    const Score result = score(Modulation::Dbpsk, 4.0, 40);
    // 25920 bits: about 3 standard deviations of the measured rate.
    CHECK_NEAR(result.error_rate, 0.5 * std::exp(-powerRatioFromDb(4.0)), 0.008);
    CHECK_NEAR(result.predicted_rate / result.error_rate, 1.0, 0.2);
    // The frame measures its own Es/N0.
    CHECK_NEAR(dbFromPowerRatio(result.quality.signal_per_bin / result.quality.noise_per_bin), 4.0,
               0.5);
}

ULTRA_TEST(dqpskMeetsTheory) {
    const double eb_n0_db = 6.0;
    const Score result = score(Modulation::Dqpsk, eb_n0_db + dbFromPowerRatio(2.0), 10);
    CHECK_NEAR(result.error_rate, dqpskBitErrorRate(powerRatioFromDb(eb_n0_db)), 0.004);
    CHECK_NEAR(result.predicted_rate / result.error_rate, 1.0, 0.2);
}

// The chirp leaves up to the multipath phantom (5.8 Hz on ITU Poor); the frame removes the rest.
ULTRA_TEST(dqpskRemovesTheResidualCfo) {
    for (const double error : {-5.5, 5.5}) {
        const Score result = score(Modulation::Dqpsk, 11.0, 4, error);
        CHECK_NEAR(result.quality.residual_cfo_hz, -error, 0.15);
        CHECK(result.error_rate < 0.01);
    }
}

// On a frame the chirp read exactly, the residual estimate is noise: applied, it turns every step
// by its error (a held copy then joins degraded). Below its significance it is left alone.
ULTRA_TEST(aResidualWithinItsNoiseIsLeftAlone) {
    for (const double es_n0_db : {-2.0, 0.0, 2.0}) {
        int applied = 0;
        DpskDemodulator demodulator(Modulation::Dqpsk);
        for (std::uint64_t seed = 1; seed <= 40; ++seed) {
            const Frame frame = receive(Modulation::Dqpsk, es_n0_db, seed);
            std::vector<float> llrs(frame.bits.size());
            applied +=
                demodulator.demodulate(frame.analytic, frame.grid, 7.0, llrs).residual_cfo_hz != 0.0
                    ? 1
                    : 0;
        }
        CHECK(applied <= 1);
    }
}

// The chirp's phantom at a low SNR: a residual too weak to stand out of its noise is still read,
// and removed when asked (the CRC's second reading, docs/design/rx.md) it beats keeping to the
// chirp. Measured, 200 frames: DQPSK 3 dB 4 Hz off BER 0.227 significant, 0.202 removed.
ULTRA_TEST(aWeakResidualIsReadAndRemovedWhenAsked) {
    const Score gated = score(Modulation::Dqpsk, 3.0, 40, 4.0);
    const Score removed = score(Modulation::Dqpsk, 3.0, 40, 4.0, ResidualCfo::Remove);
    CHECK(removed.error_rate < gated.error_rate);
    CHECK(removed.quality.residual_cfo_hz != 0.0);
    CHECK(removed.quality.residual_estimate_hz == removed.quality.residual_cfo_hz);
}

ULTRA_TEST(dpskReadsNoAbsoluteLevel) {
    Frame frame = receive(Modulation::Dqpsk, 8.0, 7);
    std::vector<float> reference(frame.bits.size());
    std::vector<float> quiet(frame.bits.size());
    DpskDemodulator demodulator(Modulation::Dqpsk);
    demodulator.demodulate(frame.analytic, frame.grid, 7.0, reference);
    for (dsp::Complex& sample : frame.analytic)
        sample *= 1e-4f;
    demodulator.demodulate(frame.analytic, frame.grid, 7.0, quiet);
    for (std::size_t n = 0; n < reference.size(); ++n)
        CHECK_NEAR(quiet[n], reference[n], 1e-3 * (1.0 + std::abs(reference[n])));
}

ULTRA_TEST(dpskGivesNoEvidenceFromSilence) {
    Frame frame = receive(Modulation::Dbpsk, 10.0, 8);
    for (dsp::Complex& sample : frame.analytic)
        sample = 0.0f;
    std::vector<float> llrs(frame.bits.size(), 1.0f);
    DpskDemodulator(Modulation::Dbpsk).demodulate(frame.analytic, frame.grid, 7.0, llrs);
    for (const float llr : llrs)
        CHECK(llr == 0.0f);
}

// A frame cut by digital silence reads as its heard part alone (as
// fsk16ReadsACutFrameAsItsHeardPart).
ULTRA_TEST(dpskReadsACutFrameAsItsHeardPart) {
    Frame frame = receive(Modulation::Dbpsk, 8.0, 9);
    std::vector<float> whole(frame.bits.size());
    DpskDemodulator demodulator(Modulation::Dbpsk);
    const FrameQuality whole_quality =
        demodulator.demodulate(frame.analytic, frame.grid, 7.0, whole);
    const std::size_t cut = frame.grid.count / 2;
    const auto at =
        static_cast<std::size_t>(std::llround(frame.grid.first)) + cut * kRobustSymbolSamples;
    std::fill(frame.analytic.begin() + static_cast<std::ptrdiff_t>(at), frame.analytic.end(),
              dsp::Complex{});
    std::vector<float> heard(frame.bits.size());
    const FrameQuality heard_quality =
        demodulator.demodulate(frame.analytic, frame.grid, 7.0, heard);
    // Step k joins symbols k - 1 and k: the heard ones are the first cut - 1.
    const std::size_t heard_bits = (cut - 1) * kDpskCarriers;
    double whole_sum = 0.0;
    double heard_sum = 0.0;
    for (std::size_t n = 0; n < heard_bits; ++n) {
        whole_sum += std::abs(whole[n]);
        heard_sum += std::abs(heard[n]);
    }
    CHECK_NEAR(heard_sum / whole_sum, 1.0, 0.1);
    for (std::size_t n = heard_bits; n < heard.size(); ++n)
        CHECK(heard[n] == 0.0f);
    CHECK_NEAR(heard_quality.signal_per_bin / heard_quality.noise_per_bin,
               whole_quality.signal_per_bin / whole_quality.noise_per_bin,
               0.1 * whole_quality.signal_per_bin / whole_quality.noise_per_bin);
}

}  // namespace ultra::phy
