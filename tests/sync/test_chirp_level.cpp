#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <numbers>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "phy/ofdm.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::sync {

namespace {

constexpr double kNoiseSigma = 0.01;  // complex noise, per sample
constexpr double kCfoHz = 17.0;
constexpr SampleTime kLead = 2000;

constexpr ChirpPlace kPlace{
    .start = static_cast<double>(kLead), .cfo_hz = kCfoHz, .order = ChirpOrder::UpDown};

ChirpPlace placeIn(ChirpOrder order) {
    ChirpPlace place = kPlace;
    place.order = order;
    return place;
}

// One dual chirp of `geometry` in `order` and squared envelope `power` in complex white noise of
// `noise_sigma` per sample.
std::vector<dsp::Complex> received(const ChirpGeometry& geometry, double power, double noise_sigma,
                                   std::uint64_t seed, ChirpOrder order = ChirpOrder::UpDown) {
    const SampleTime spacing = sweepSpacingSamples(geometry);
    std::vector<dsp::Complex> analytic(static_cast<std::size_t>(kLead + 2 * spacing + kLead));
    sim::Random random(seed);
    for (dsp::Complex& sample : analytic)
        sample = dsp::Complex(noise_sigma * random.complexGaussian());
    for (const bool up : {true, false}) {
        const SampleTime first = kLead + (up == (order == ChirpOrder::UpDown) ? 0 : spacing);
        const std::vector<dsp::Complex> sweep = chirpSweep(geometry, up);
        for (std::size_t n = 0; n < sweep.size(); ++n) {
            const auto at = static_cast<std::size_t>(first) + n;
            const double phase =
                2.0 * std::numbers::pi * kCfoHz * static_cast<double>(at) / kSampleRateHz;
            analytic[at] += dsp::Complex(std::sqrt(power) * std::complex<double>(sweep[n]) *
                                         std::polar(1.0, phase));
        }
    }
    return analytic;
}

// The channel SNR read from one dual chirp at `snr_db` in complex white noise, over the truth.
double readingOverTruth(const ChirpGeometry& geometry, double snr_db, std::uint64_t seed,
                        ChirpOrder order) {
    const double noise_power = kNoiseSigma * kNoiseSigma;
    const double power = std::pow(10.0, snr_db / 10.0) * noise_power * kSnrNoiseBandwidthHz /
                         kSampleRateHz;  // |A|^2 for that SNR
    // Each block's projection is read in power: the CFO's phase at its start does not matter.
    const double read_db = chirpChannelSnrDb(received(geometry, power, kNoiseSigma, seed, order),
                                             placeIn(order), geometry);
    return std::pow(10.0, (read_db - snr_db) / 10.0);
}

// Two equal paths the design delay apart (phy::kDesignDelaySamples, 2 ms: ITU Poor's), the second
// at a phase drawn from `seed`, `power` between them, in complex white noise of kNoiseSigma.
std::vector<dsp::Complex> twoPaths(const ChirpGeometry& geometry, double power,
                                   std::uint64_t seed) {
    std::vector<dsp::Complex> analytic = received(geometry, power / 2.0, kNoiseSigma, seed);
    const std::vector<dsp::Complex> echo = received(geometry, power / 2.0, 0.0, seed);
    sim::Random random(seed + 7919);
    const std::complex<double> turn = std::polar(1.0, 2.0 * std::numbers::pi * random.uniform());
    const std::size_t delay = phy::kDesignDelaySamples;
    for (std::size_t n = delay; n < analytic.size(); ++n)
        analytic[n] += dsp::Complex(std::complex<double>(echo[n - delay]) * turn);
    return analytic;
}

// 200 readings of `geometry` at `snr_db`: their spread is the law's within the sampling error (5 %,
// so 20 % is four of it), and they have no bias.
void checkReadingLaw(const ChirpGeometry& geometry, double snr_db, std::uint64_t& seed,
                     ChirpOrder order = ChirpOrder::UpDown) {
    constexpr int kReadings = 200;
    double sum = 0.0;
    double sum_squares = 0.0;
    for (int i = 0; i < kReadings; ++i) {
        const double ratio = readingOverTruth(geometry, snr_db, seed++, order);
        sum += ratio;
        sum_squares += ratio * ratio;
    }
    const double mean = sum / kReadings;
    const double spread = std::sqrt((sum_squares - kReadings * mean * mean) / (kReadings - 1));
    const double law = chirpSnrReadingSigma(geometry, std::pow(10.0, snr_db / 10.0));
    CHECK(spread >= 0.8 * law && spread <= 1.2 * law);
    CHECK(std::abs(mean - 1.0) <= 4.0 * law / std::sqrt(static_cast<double>(kReadings)));
}

}  // namespace

// The reading spreads as its law at -12 dB (the projection's noise dominates), 0 dB and 20 dB (the
// gap reading's 1 / D dominates: the 0.3 dB of docs/design/sync.md), for the full wideband chirp
// and the short one (a quarter of the sweep's energy, half the gap blocks); and in link's DownUp
// order at 0 dB.
ULTRA_TEST(theSnrReadingSpreadsAsItsLaw) {
    std::uint64_t seed = 1;
    for (const ChirpGeometry* geometry : {&kWideChirp, &kWideShortChirp}) {
        for (const double snr_db : {-12.0, 0.0, 20.0})
            checkReadingLaw(*geometry, snr_db, seed);
        checkReadingLaw(*geometry, 0.0, seed, ChirpOrder::DownUp);
    }
}

// A channel of two equal paths the design delay apart reads its whole power on either chirp, 40
// phases at 20 dB within 0.5 dB on the mean: each projection block is short enough that the late
// path's offset (the sweep's rate times the delay: 9.6 Hz on the full chirp, 38.4 Hz on the
// short one) keeps most of its power (the short chirp read 2.8 dB low in 1024-sample blocks).
ULTRA_TEST(aPathAtTheDesignDelayReadsOnEitherChirp) {
    constexpr double kSnrDb = 20.0;
    constexpr int kPhases = 40;
    const double noise_power = kNoiseSigma * kNoiseSigma;
    const double power =
        std::pow(10.0, kSnrDb / 10.0) * noise_power * kSnrNoiseBandwidthHz / kSampleRateHz;
    for (const ChirpGeometry* geometry : {&kWideChirp, &kWideShortChirp}) {
        double sum = 0.0;
        for (int k = 0; k < kPhases; ++k) {
            const std::uint64_t seed = 500 + static_cast<std::uint64_t>(k);
            const double read_db =
                chirpChannelSnrDb(twoPaths(*geometry, power, seed), kPlace, *geometry);
            sum += std::pow(10.0, (read_db - kSnrDb) / 10.0);
        }
        const double mean_db = 10.0 * std::log10(sum / kPhases);
        CHECK(mean_db > -0.5 && mean_db < 0.5);
    }
}

// The projection block follows the sweep's rate: the full wideband chirp's 1024 samples, a quarter
// of them on the short chirp (four times the rate), the 500 Hz chirp at the cap (its slower sweep
// would allow more than its coherence does).
ULTRA_TEST(theProjectionBlockFollowsTheSweepRate) {
    CHECK(chirpProjectionSamples(kWideChirp) == 1024);
    CHECK(chirpProjectionSamples(kWideShortChirp) == 256);
    CHECK(chirpProjectionSamples(kNarrowChirp) == 1024);
}

// Every chirp's gaps hold the noise reading's block between their guards: a gap too short for
// it (the short chirp's first 25 ms) left every frame behind that chirp without an SNR reading.
ULTRA_TEST(everyChirpsGapHoldsItsNoiseReading) {
    for (const ChirpGeometry* geometry : {&kWideChirp, &kNarrowChirp, &kWideShortChirp})
        CHECK(sweepSpacingSamples(*geometry) - sweepSamples(*geometry) >=
              static_cast<SampleTime>(kMinGapSamples));
}

// The reading's edges: no gap block in the span is no reading (NaN), a span of digital silence
// shows no chirp (-inf), and a chirp over an exactly silent gap reads +inf.
ULTRA_TEST(theSnrReadingsEdgesAreNoneNoSignalAndNoNoise) {
    std::vector<dsp::Complex> chirp = received(kWideChirp, 1e-4, 0.0, 1);
    CHECK(chirpChannelSnrDb(chirp, kPlace, kWideChirp) == std::numeric_limits<double>::infinity());
    const std::vector<dsp::Complex> silence(chirp.size());
    CHECK(chirpChannelSnrDb(silence, kPlace, kWideChirp) ==
          -std::numeric_limits<double>::infinity());
    chirp.resize(static_cast<std::size_t>(kLead + sweepSamples(kWideChirp)));  // the gaps cut off
    CHECK(std::isnan(chirpChannelSnrDb(chirp, kPlace, kWideChirp)));
}

}  // namespace ultra::sync
