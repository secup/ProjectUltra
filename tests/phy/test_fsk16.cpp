#include <cmath>
#include <complex>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "dsp/analytic.hpp"
#include "phy/fsk16.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"

namespace ultra::phy {

namespace {

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr std::size_t kLead = 4800;
constexpr std::size_t kSymbols = 162;  // a short control frame: 648 air bits
constexpr dsp::AnalyticDesign kAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

struct Frame {
    std::vector<std::uint8_t> bits;
    std::vector<dsp::Complex> analytic;  // the receiver's
    SymbolGrid grid;
};

// One frame of random bits through a transmitter's analytic filter, a simulated path and receiver
// (noise at snr_db, a 3 Hz dial offset) and the receiver's analytic filter.
Frame receive(double snr_db, std::uint64_t seed) {
    sim::Random random(seed);
    Frame frame;
    for (std::size_t n = 0; n < kFsk16BitsPerSymbol * kSymbols; ++n)
        frame.bits.push_back(random.uniform() < 0.5 ? 0 : 1);
    std::vector<float> audio(kLead, 0.0f);
    fsk16Modulate(frame.bits, kAmplitude, audio);
    audio.resize(audio.size() + kLead, 0.0f);
    dsp::AnalyticFilter tx_analytic(kAnalytic, kSampleRateHz);
    std::vector<dsp::Complex> sent(audio.size());
    tx_analytic.process(audio, sent);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, kAmplitude, kNoiseSigma);
    path_config.dial_offset_hz = 3.0;
    sim::Path path(path_config, random);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (std::size_t n = 0; n < audio.size(); ++n)
        audio[n] = receiver.step(path.step(std::complex<double>(sent[n])), false);
    dsp::AnalyticFilter rx_analytic(kAnalytic, kSampleRateHz);
    frame.analytic.resize(audio.size());
    rx_analytic.process(audio, frame.analytic);
    frame.grid = {.first = static_cast<double>(kLead + tx_analytic.delaySamples() +
                                               rx_analytic.delaySamples()),
                  .stride = static_cast<double>(kRobustSymbolSamples),
                  .count = kSymbols};
    return frame;
}

std::vector<float> demodulate(const Frame& frame) {
    std::vector<float> llrs(frame.bits.size());
    Fsk16Demodulator demodulator;
    demodulator.demodulate(frame.analytic, frame.grid, 3.0, llrs);
    return llrs;
}

// Noncoherent orthogonal 16-FSK's bit error rate: each wrong tone is equally likely, so 8 of 15
// symbol errors flip a given bit.
double theoryBitErrorRate(double es_n0) {
    double symbol_errors = 0.0;
    double binomial = 1.0;
    for (int k = 1; k < kFsk16Tones; ++k) {
        binomial = binomial * (kFsk16Tones - k) / k;
        const double sign = k % 2 == 1 ? 1.0 : -1.0;
        symbol_errors +=
            sign * binomial / (k + 1) * std::exp(-static_cast<double>(k) / (k + 1) * es_n0);
    }
    return symbol_errors * 8.0 / 15.0;
}

}  // namespace

ULTRA_TEST(fsk16TonesSitOnTheirBins) {
    CHECK_NEAR(fsk16ToneHz(0), 468.75, 1e-9);
    CHECK_NEAR(fsk16ToneHz(15), 2578.125, 1e-9);
}

ULTRA_TEST(fsk16RoundTripsWithoutNoise) {
    const Frame frame = receive(80.0, 1);
    const std::vector<float> llrs = demodulate(frame);
    int wrong = 0;
    for (std::size_t n = 0; n < llrs.size(); ++n)
        wrong += (llrs[n] < 0.0f) != (frame.bits[n] == 1) ? 1 : 0;
    CHECK(wrong == 0);
}

// The channel scale's SNR (PEP over noise in 3 kHz) is Es/N0 times 46.875 / 3000 for a constant
// envelope at the peak.
ULTRA_TEST(fsk16BitErrorRateMeetsTheory) {
    const double snr_db = -12.0;
    const double es_n0 =
        powerRatioFromDb(snr_db) * kSnrNoiseBandwidthHz * kRobustSymbolSamples / kSampleRateHz;
    long errors = 0;
    long bits = 0;
    double predicted = 0.0;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const Frame frame = receive(snr_db, seed);
        const std::vector<float> llrs = demodulate(frame);
        for (std::size_t n = 0; n < llrs.size(); ++n) {
            errors += (llrs[n] < 0.0f) != (frame.bits[n] == 1) ? 1 : 0;
            predicted += 1.0 / (1.0 + std::exp(std::abs(static_cast<double>(llrs[n]))));
            ++bits;
        }
    }
    const double rate = static_cast<double>(errors) / static_cast<double>(bits);
    // 6480 bits: three standard deviations of the measured rate.
    CHECK_NEAR(rate, theoryBitErrorRate(es_n0), 0.015);
    // Calibrated soft bits predict their own error rate.
    CHECK_NEAR(predicted / static_cast<double>(bits) / rate, 1.0, 0.1);
}

ULTRA_TEST(fsk16ReadsNoAbsoluteLevel) {
    Frame frame = receive(0.0, 2);
    const std::vector<float> reference = demodulate(frame);
    for (dsp::Complex& sample : frame.analytic)
        sample *= 1e-4f;
    const std::vector<float> quiet = demodulate(frame);
    for (std::size_t n = 0; n < reference.size(); ++n)
        CHECK_NEAR(quiet[n], reference[n], 1e-3 * (1.0 + std::abs(reference[n])));
}

ULTRA_TEST(fsk16GivesNoEvidenceFromSilenceOrBeyondTheSpan) {
    Frame frame = receive(20.0, 3);
    frame.grid.first += 30.0 * kRobustSymbolSamples;  // the last 30 symbols lie past the span
    std::vector<float> llrs = demodulate(frame);
    constexpr std::size_t kPastSpan =
        std::size_t{25} * kFsk16BitsPerSymbol;  // the last 25 symbols' soft bits
    for (std::size_t n = llrs.size() - kPastSpan; n < llrs.size(); ++n)
        CHECK(llrs[n] == 0.0f);
    for (dsp::Complex& sample : frame.analytic)
        sample = 0.0f;
    llrs = demodulate(frame);
    for (const float llr : llrs)
        CHECK(llr == 0.0f);
}

}  // namespace ultra::phy
