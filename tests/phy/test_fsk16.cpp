#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <limits>
#include <numbers>
#include <utility>
#include <vector>

#include "base/units.hpp"
#include "channel.hpp"
#include "check.hpp"
#include "phy/fsk16.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"

namespace ultra::phy {

namespace {

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr std::size_t kLead = 4800;
constexpr std::size_t kSymbols = 162;  // 648 bits for the ACK tone bank's statistics

struct Frame {
    std::vector<std::uint8_t> bits;
    std::vector<dsp::Complex> analytic;  // the receiver's
    SymbolGrid grid;
};

// One frame of random bits through a transmitter's analytic filter, a simulated path and receiver
// (noise at snr_db, a 3 Hz dial offset) and the receiver's analytic filter.
Frame receive(double snr_db, std::uint64_t seed, const ToneBank& bank = kWideTones) {
    sim::Random random(seed);
    Frame frame;
    for (std::size_t n = 0; n < kFsk16BitsPerSymbol * kSymbols; ++n)
        frame.bits.push_back(random.uniform() < 0.5 ? 0 : 1);
    std::vector<float> audio(kLead, 0.0f);
    fsk16Modulate(bank, frame.bits, kAmplitude, audio);
    audio.resize(audio.size() + kLead, 0.0f);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(snr_db, kAmplitude, kNoiseSigma);
    path_config.dial_offset_hz = 3.0;
    test::Received received = test::throughChannel(audio, path_config, kNoiseSigma, random);
    frame.analytic = std::move(received.analytic);
    frame.grid = {.first = static_cast<double>(kLead) + received.delay,
                  .stride = static_cast<double>(bank.symbol_samples),
                  .count = kSymbols};
    return frame;
}

std::vector<float> demodulate(const Frame& frame, const ToneBank& bank = kWideTones) {
    std::vector<float> llrs(frame.bits.size());
    Fsk16Demodulator demodulator(bank);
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
    struct Edge {
        const ToneBank& bank;
        int tone;
        double hz;
    };
    for (const Edge& edge : {Edge{kWideTones, 0, 468.75}, Edge{kWideTones, 15, 2578.125},
                             Edge{kNarrowTones, 0, 1335.9375}, Edge{kNarrowTones, 15, 1687.5}}) {
        std::vector<float> audio;
        fsk16AppendTone(edge.bank, edge.tone, 1.0, audio);
        CHECK(audio.size() == edge.bank.symbol_samples);
        for (std::size_t n = 0; n < audio.size(); ++n) {
            const double phase =
                2.0 * std::numbers::pi * edge.hz * static_cast<double>(n) / kSampleRateHz;
            CHECK_NEAR(audio[n], std::cos(phase), std::numeric_limits<float>::epsilon());
        }
    }
}

ULTRA_TEST(fsk16RoundTripsWithoutNoise) {
    const Frame frame = receive(80.0, 1);
    const std::vector<float> llrs = demodulate(frame);
    int wrong = 0;
    for (std::size_t n = 0; n < llrs.size(); ++n)
        wrong += (llrs[n] < 0.0f) != (frame.bits[n] == 1) ? 1 : 0;
    CHECK(wrong == 0);
}

// The channel scale's SNR (PEP over noise in 3 kHz) is Es/N0 over the symbol's length times 3 kHz
// for a constant envelope at the peak: at 500 Hz, symbols twice as long, the same Es/N0 3 dB lower.
ULTRA_TEST(fsk16BitErrorRateMeetsTheory) {
    for (const auto& [band, snr_db] :
         {std::pair{Band::Wide, -12.0}, std::pair{Band::Narrow, -15.0}}) {
        const ToneBank& bank = toneBankOf(band);
        const double es_n0 = powerRatioFromDb(snr_db) * kSnrNoiseBandwidthHz *
                             static_cast<double>(bank.symbol_samples) / kSampleRateHz;
        long errors = 0;
        long bits = 0;
        double predicted = 0.0;
        for (std::uint64_t seed = 1; seed <= 10; ++seed) {
            const Frame frame = receive(snr_db, seed, bank);
            const std::vector<float> llrs = demodulate(frame, bank);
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

// A frame cut by digital silence (its receiver fed zeros once its own station keyed) reads as its
// heard part alone: there the soft bits and the carrier ratio of the whole frame, within the law's
// estimate from half the symbols, and no soft bits after the cut.
ULTRA_TEST(fsk16NoiseOnTheTonesCountsAnEmptyBin) {
    // One tone on its bin exactly, straight into the demodulator: the 15 empty bins say the noise
    // is nothing. Bin 0's tone is a constant, whose other bins the FFT leaves at exactly 0.
    const auto samples = kNarrowTones.symbol_samples;
    const std::vector<dsp::Complex> tone(4 * samples, dsp::Complex(1.0F, 0.0F));
    ToneBank bank = kNarrowTones;
    bank.first_bin = 0;
    constexpr std::array<std::size_t, 1> kOnTheTones{0};
    bank.noise_bins = kOnTheTones;
    CHECK(bank.noiseOnTones());
    std::vector<float> llrs(std::size_t{4} * kFsk16BitsPerSymbol);
    const FrameQuality quality = Fsk16Demodulator(bank).demodulate(
        tone, {.first = 0.0, .stride = static_cast<double>(samples), .count = 4}, 0.0, llrs);
    CHECK(quality.signal_per_bin > 1e6 * quality.noise_per_bin);
    CHECK(std::ranges::all_of(llrs, [](float llr) { return std::abs(llr) > 10.0F; }));
}

ULTRA_TEST(fsk16ReadsACutFrameAsItsHeardPart) {
    Frame frame = receive(0.0, 4);
    std::vector<float> whole(frame.bits.size());
    Fsk16Demodulator demodulator(kWideTones);
    const FrameQuality whole_quality =
        demodulator.demodulate(frame.analytic, frame.grid, 3.0, whole);
    const std::size_t cut = kSymbols / 2;
    const auto at =
        static_cast<std::size_t>(std::llround(frame.grid.first)) + cut * kRobustSymbolSamples;
    std::fill(frame.analytic.begin() + static_cast<std::ptrdiff_t>(at), frame.analytic.end(),
              dsp::Complex{});
    std::vector<float> heard(frame.bits.size());
    const FrameQuality heard_quality =
        demodulator.demodulate(frame.analytic, frame.grid, 3.0, heard);
    double whole_sum = 0.0;
    double heard_sum = 0.0;
    for (std::size_t n = 0; n < cut * kFsk16BitsPerSymbol; ++n) {
        whole_sum += std::abs(whole[n]);
        heard_sum += std::abs(heard[n]);
    }
    CHECK_NEAR(heard_sum / whole_sum, 1.0, 0.1);
    for (std::size_t n = cut * kFsk16BitsPerSymbol; n < heard.size(); ++n)
        CHECK(heard[n] == 0.0f);
    CHECK_NEAR(heard_quality.signal_per_bin / heard_quality.noise_per_bin,
               whole_quality.signal_per_bin / whole_quality.noise_per_bin,
               0.1 * whole_quality.signal_per_bin / whole_quality.noise_per_bin);
}

}  // namespace ultra::phy
