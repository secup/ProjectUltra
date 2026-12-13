#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_level.hpp"

namespace ultra::sync {

namespace {

constexpr double kNoiseSigma = 0.01;  // complex noise, per sample
constexpr double kCfoHz = 17.0;
constexpr SampleTime kLead = 2000;

// The channel SNR read from one dual chirp at `snr_db` in complex white noise, over the truth.
double readingOverTruth(double snr_db, std::uint64_t seed) {
    const double noise_power = kNoiseSigma * kNoiseSigma;
    const double power = std::pow(10.0, snr_db / 10.0) * noise_power * kSnrNoiseBandwidthHz /
                         kSampleRateHz;  // |A|^2 for that SNR
    const SampleTime spacing = sweepSpacingSamples(kWideChirp);
    std::vector<dsp::Complex> analytic(static_cast<std::size_t>(kLead + 2 * spacing + kLead));
    sim::Random random(seed);
    for (dsp::Complex& sample : analytic)
        sample = dsp::Complex(kNoiseSigma * random.complexGaussian());
    for (const bool up : {true, false}) {
        const SampleTime first = kLead + (up ? 0 : spacing);
        const std::vector<dsp::Complex> sweep = chirpSweep(kWideChirp, up);
        for (std::size_t n = 0; n < sweep.size(); ++n) {
            const auto at = static_cast<std::size_t>(first) + n;
            const double phase =
                2.0 * std::numbers::pi * kCfoHz * static_cast<double>(at) / kSampleRateHz;
            analytic[at] += dsp::Complex(std::sqrt(power) * std::complex<double>(sweep[n]) *
                                         std::polar(1.0, phase));
        }
    }
    // Each block's projection is read in power: the CFO's phase at its start does not matter.
    const auto lead = static_cast<double>(kLead);
    const double noise = chirpGapNoise(
        analytic, {.start = lead, .cfo_hz = kCfoHz, .order = ChirpOrder::UpDown}, kWideChirp);
    const double read =
        chirpPower(analytic, {.start = lead, .cfo_hz = kCfoHz, .order = ChirpOrder::UpDown},
                   kWideChirp, noise) /
        (noise * kSnrNoiseBandwidthHz / kSampleRateHz);
    return read / std::pow(10.0, snr_db / 10.0);
}

}  // namespace

// The reading's spread is the law's, within the sampling error of 200 readings (5 %, so 20 % is
// four of it), at -12 dB (the projection's noise dominates), 0 dB and 20 dB (the gap reading's
// 1 / D dominates: the 0.3 dB of docs/design/sync.md); and the reading has no bias.
ULTRA_TEST(theSnrReadingSpreadsAsItsLaw) {
    constexpr int kReadings = 200;
    std::uint64_t seed = 1;
    for (const double snr_db : {-12.0, 0.0, 20.0}) {
        double sum = 0.0;
        double sum_squares = 0.0;
        for (int i = 0; i < kReadings; ++i) {
            const double ratio = readingOverTruth(snr_db, seed++);
            sum += ratio;
            sum_squares += ratio * ratio;
        }
        const double mean = sum / kReadings;
        const double spread = std::sqrt((sum_squares - kReadings * mean * mean) / (kReadings - 1));
        const double law = chirpSnrReadingSigma(kWideChirp, std::pow(10.0, snr_db / 10.0));
        CHECK(spread >= 0.8 * law && spread <= 1.2 * law);
        CHECK(std::abs(mean - 1.0) <= 4.0 * law / std::sqrt(static_cast<double>(kReadings)));
    }
}

}  // namespace ultra::sync
