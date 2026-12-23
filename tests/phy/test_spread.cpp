#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <utility>
#include <vector>

#include "base/bits.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "phy/spread.hpp"
#include "sim/random.hpp"
#include "spread_trial.hpp"

namespace ultra::phy {

namespace {

using test::kSpreadAmplitude;

// A short frame for the modem's own tests: 40 blocks, 560 air bits, 2.56 s.
constexpr std::size_t kShortBits = 40 * kSpreadBlockAirBits;
constexpr std::size_t kHalfBits = 80 * kSpreadBlockAirBits;  // 5.12 s

std::vector<std::uint8_t> randomAir(std::size_t air_bits, std::uint64_t seed) {
    sim::Random random(seed);
    std::vector<std::uint8_t> air((air_bits + 7) / 8);
    for (std::uint8_t& byte : air)
        byte = static_cast<std::uint8_t>(random.next() >> 56U);
    return air;
}

int airBit(const std::vector<std::uint8_t>& air, std::size_t n) {
    return bitOf(air, n);
}

std::vector<float> modulated(const std::vector<std::uint8_t>& air, std::size_t air_bits,
                             const SpreadGeometry& geometry = kWideSpread) {
    std::vector<float> audio;
    spreadModulate(geometry, air, air_bits, kSpreadAmplitude, audio);
    return audio;
}

std::vector<float> demodulate(const test::SpreadReception& reception, const RobustFrameRead& read,
                              std::size_t air_bits, const SpreadGeometry& geometry = kWideSpread) {
    SpreadDemodulator demodulator(geometry, air_bits);
    std::vector<float> llrs(air_bits);
    demodulator.demodulate(read, reception.analytic, llrs);
    return llrs;
}

std::size_t wrongBits(const std::vector<float>& llrs, const std::vector<std::uint8_t>& air) {
    std::size_t wrong = 0;
    for (std::size_t n = 0; n < llrs.size(); ++n)
        wrong += (llrs[n] < 0.0F) != (airBit(air, n) == 1) ? 1 : 0;
    return wrong;
}

// Coherent BPSK's bit error rate at a slot's Es/N0: a constant envelope at the PEP gives each
// slot Es/N0 = SNR x 3000 Hz x its length.
double coherentBitErrors(const SpreadGeometry& geometry, double snr_db) {
    const double es_n0 = powerRatioFromDb(snr_db) * kSnrNoiseBandwidthHz *
                         static_cast<double>(geometry.slotSamples()) / kSampleRateHz;
    return 0.5 * std::erfc(std::sqrt(es_n0));
}

}  // namespace

ULTRA_TEST(spreadFrameIsWholeRobustSymbols) {
    CHECK(spreadAirBits(1) == kSpreadBlockAirBits);
    CHECK(spreadAirBits(2240) == 2240);
    CHECK(spreadFrameSamples(kWideSpread, 2240) == 480 * kRobustSymbolSamples);
    CHECK(modulated(randomAir(kShortBits, 1), kShortBits).size() ==
          spreadFrameSamples(kWideSpread, kShortBits));
}

// A short frame is a whole number of carrier cycles and its chip train is cyclic: the audio is
// periodic over the frame, so one transform of it is its exact spectrum, no window, no leakage.
std::vector<dsp::Complex> spectrumOf(const std::vector<float>& audio) {
    const dsp::Fft fft(audio.size());
    std::vector<dsp::Complex> spectrum(audio.begin(), audio.end());
    fft.forward(spectrum);
    return spectrum;
}

// MSK's chips alternate axes and their half-sines overlap as sin and cos, so the complex envelope
// is constant. The radio sends the audio's analytic envelope: MSK's spectrum past the carrier's
// 1500 Hz below it (0.25 % of its power, from its density [cos(2 pi f T) / (1 - 16 f^2 T^2)]^2)
// folds back as a ripple of sqrt(2 x 0.0025) = 7 % RMS, whose largest of a frame's ~5000
// independent values (a chip apart) reaches sqrt(ln 5000) x 7 % = 20 %: 1.6 dB over the mean
// power at most. A plain BPSK chip train on one axis passes through zero, 3 dB.
ULTRA_TEST(spreadEnvelopeIsConstant) {
    const std::vector<float> audio = modulated(randomAir(kShortBits, 2), kShortBits);
    std::vector<dsp::Complex> analytic = spectrumOf(audio);
    const std::size_t size = analytic.size();
    for (std::size_t k = 1; k < size / 2; ++k)
        analytic[k] *= 2.0F;
    for (std::size_t k = size / 2 + 1; k < size; ++k)
        analytic[k] = dsp::Complex{};
    dsp::Fft(size).inverse(analytic);
    double mean = 0.0;
    double peak = 0.0;
    for (const dsp::Complex& sample : analytic) {
        mean += std::norm(sample);
        peak = std::max(peak, static_cast<double>(std::norm(sample)));
    }
    mean /= static_cast<double>(size);
    CHECK_NEAR(mean / (kSpreadAmplitude * kSpreadAmplitude), 1.0, 0.01);
    CHECK(peak / mean <= powerRatioFromDb(1.6));
}

// MSK's 99 % power band is 1.18 times the chip rate (its density integrates to 99.1 % inside
// 1500 +- 1200 Hz): the chirp's band, 300-2700 Hz.
ULTRA_TEST(spreadSpectrumLiesInTheBand) {
    const std::vector<float> audio = modulated(randomAir(kShortBits, 3), kShortBits);
    const std::vector<dsp::Complex> spectrum = spectrumOf(audio);
    double inside = 0.0;
    double total = 0.0;
    for (std::size_t k = 1; k < spectrum.size() / 2; ++k) {
        const double hz =
            static_cast<double>(k) * kSampleRateHz / static_cast<double>(spectrum.size());
        total += std::norm(spectrum[k]);
        inside += hz >= 300.0 && hz <= 2700.0 ? std::norm(spectrum[k]) : 0.0;
    }
    CHECK(inside / total >= 0.99);
}

// A strong frame read through two equal static paths 2 ms apart (ITU Poor's delay), the chirp's
// lock 30 samples late and its CFO 4 Hz off (inside the phantom bound): every bit right.
ULTRA_TEST(spreadRoundTripsThroughTwoPathsAndAnOffsetChirp) {
    const std::vector<std::uint8_t> air = randomAir(kShortBits, 4);
    const test::SpreadReception reception = test::receiveSpread(
        modulated(air, kShortBits), {.snr_db = 30.0, .late_ray_samples = 96}, 4);
    RobustFrameRead read = test::spreadReadOf(reception, 0.0);
    read.first += 30.0;
    read.cfo_hz += 4.0;
    SpreadDemodulator demodulator(kWideSpread, kShortBits);
    std::vector<float> llrs(kShortBits);
    demodulator.demodulate(read, reception.analytic, llrs);
    CHECK(wrongBits(llrs, air) == 0);
    const auto found = test::acquiredPaths(kShortBits, read, reception.analytic);
    CHECK(found.significant && found.delays_samples.size() >= 2);
    CHECK_NEAR(found.cfo_hz, -4.0, 0.05);
}

// A point of the soft bits' calibration check: a frame's ratio of the errors its odds predict to
// the errors it makes spreads `ratio_spread` (measured over 30 frames; derivation below).
struct CalibrationPoint {
    Band band;
    double snr_db;
    double ratio_spread;
};

// On AWGN the soft bits' error rate is coherent BPSK's within the pilots' estimation loss (the
// whole frame's pilots, 0.1 dB at most here), and they predict it: over 16 frames the errors their
// own odds predict meet the count within three standard errors. A frame's ratio spreads with the
// pilots-only gain's amplitude, which scales the soft bits by 1 / sqrt(2 Es/N0 pilots) (8 % at
// -14 dB, 5 % at -10), and with the count's binomial (7 %, 12 %). At -10 dB the code's own chips
// in the noise reading, uncorrected, would make the ratio 1.25. At 500 Hz a slot is 1.33 times as
// long and its 2 chips weigh 4 times as much in the noise reading: the same bounds hold.
ULTRA_TEST(spreadSoftBitsMeetCoherentTheory) {
    constexpr std::uint64_t kFrames = 16;
    for (const CalibrationPoint point :
         {CalibrationPoint{.band = Band::Wide, .snr_db = -14.0, .ratio_spread = 0.14},
          CalibrationPoint{.band = Band::Wide, .snr_db = -10.0, .ratio_spread = 0.17},
          CalibrationPoint{.band = Band::Narrow, .snr_db = -14.0, .ratio_spread = 0.14},
          CalibrationPoint{.band = Band::Narrow, .snr_db = -10.0, .ratio_spread = 0.17}}) {
        const SpreadGeometry& geometry = spreadOf(point.band);
        std::size_t wrong = 0;
        std::size_t bits = 0;
        double predicted = 0.0;
        for (std::uint64_t seed = 10; seed < 10 + kFrames; ++seed) {
            const std::vector<std::uint8_t> air = randomAir(kHalfBits, seed);
            const test::SpreadReception reception = test::receiveSpread(
                modulated(air, kHalfBits, geometry), {.snr_db = point.snr_db}, seed);
            const std::vector<float> llrs =
                demodulate(reception, test::spreadReadOf(reception, 0.0), kHalfBits, geometry);
            wrong += wrongBits(llrs, air);
            for (const float llr : llrs)
                predicted += 1.0 / (1.0 + std::exp(std::abs(llr)));
            bits += llrs.size();
        }
        const double rate = static_cast<double>(wrong) / static_cast<double>(bits);
        const double best = coherentBitErrors(geometry, point.snr_db);
        const double sigma = std::sqrt(best * (1.0 - best) / static_cast<double>(bits));
        CHECK(rate > best - 3.0 * sigma);
        CHECK(rate < coherentBitErrors(geometry, point.snr_db - 0.1) + 3.0 * sigma);
        CHECK_NEAR(predicted / static_cast<double>(bits) / rate, 1.0,
                   3.0 * point.ratio_spread / std::sqrt(static_cast<double>(kFrames)));
    }
}

// The frame's signal over noise per 1024 samples is the channel's, SNR x 3000 Hz x 1024 samples: a
// frame's reading spreads 1.4 dB at -16 dB and 0.6 at -10 (measured, 60 half frames), so 16 frames'
// mean lies within three standard errors of it.
ULTRA_TEST(spreadSnrReadingIsTheChannels) {
    constexpr std::uint64_t kFrames = 16;
    for (const Band band : {Band::Wide, Band::Narrow}) {
        const SpreadGeometry& geometry = spreadOf(band);
        for (const auto& [snr_db, spread_db] : {std::pair{-16.0, 1.4}, std::pair{-10.0, 0.6}}) {
            double sum_db = 0.0;
            for (std::uint64_t seed = 40; seed < 40 + kFrames; ++seed) {
                const std::vector<std::uint8_t> air = randomAir(kHalfBits, seed);
                const test::SpreadReception reception = test::receiveSpread(
                    modulated(air, kHalfBits, geometry), {.snr_db = snr_db}, seed);
                SpreadDemodulator demodulator(geometry, kHalfBits);
                std::vector<float> llrs(kHalfBits);
                const FrameQuality quality = demodulator.demodulate(
                    test::spreadReadOf(reception, 0.0), reception.analytic, llrs);
                sum_db += dbFromPowerRatio(quality.signal_per_bin / quality.noise_per_bin);
            }
            const double truth_db =
                snr_db +
                dbFromPowerRatio(kSnrNoiseBandwidthHz * static_cast<double>(kRobustSymbolSamples) /
                                 kSampleRateHz);
            CHECK_NEAR(sum_db / static_cast<double>(kFrames), truth_db,
                       3.0 * spread_db / std::sqrt(static_cast<double>(kFrames)));
        }
    }
}

ULTRA_TEST(spreadReadsNoAbsoluteLevel) {
    const std::vector<std::uint8_t> air = randomAir(kShortBits, 5);
    test::SpreadReception reception =
        test::receiveSpread(modulated(air, kShortBits), {.snr_db = -6.0}, 5);
    const RobustFrameRead read = test::spreadReadOf(reception, 0.0);
    const std::vector<float> reference = demodulate(reception, read, kShortBits);
    for (dsp::Complex& sample : reception.analytic)
        sample *= 1e-4F;
    const std::vector<float> quiet = demodulate(reception, read, kShortBits);
    for (std::size_t n = 0; n < reference.size(); ++n)
        CHECK_NEAR(quiet[n], reference[n], 1e-3 * (1.0 + std::abs(reference[n])));
}

// Digital silence is no evidence: a frame silenced from its middle gives soft bits on its heard
// half alone, and a silent span none.
ULTRA_TEST(spreadGivesNoEvidenceFromSilence) {
    const std::vector<std::uint8_t> air = randomAir(kShortBits, 6);
    test::SpreadReception reception =
        test::receiveSpread(modulated(air, kShortBits), {.snr_db = 10.0}, 6);
    const RobustFrameRead read = test::spreadReadOf(reception, 0.0);
    const auto half =
        static_cast<std::size_t>(reception.first) + spreadFrameSamples(kWideSpread, kShortBits) / 2;
    std::fill(reception.analytic.begin() + static_cast<std::ptrdiff_t>(half),
              reception.analytic.end(), dsp::Complex{});
    std::vector<float> llrs = demodulate(reception, read, kShortBits);
    std::size_t silent = 0;
    for (std::size_t n = kShortBits * 9 / 16; n < kShortBits; ++n)
        silent += llrs[n] == 0.0F ? 1 : 0;
    CHECK(silent == kShortBits - kShortBits * 9 / 16);
    std::size_t wrong = 0;
    for (std::size_t n = 0; n < kShortBits * 7 / 16; ++n)
        wrong += (llrs[n] < 0.0F) != (airBit(air, n) == 1) ? 1 : 0;
    CHECK(wrong == 0);
    std::ranges::fill(reception.analytic, dsp::Complex{});
    llrs = demodulate(reception, read, kShortBits);
    CHECK(std::ranges::all_of(llrs, [](float llr) { return llr == 0.0F; }));
}

}  // namespace ultra::phy
