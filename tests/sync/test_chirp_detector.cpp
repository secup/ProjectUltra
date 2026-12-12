#include <cmath>
#include <complex>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/noise.hpp"
#include "sim/path.hpp"
#include "sim/random.hpp"
#include "sim/receiver.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

constexpr double kAmplitude = 0.5;
constexpr double kNoiseSigma = 0.01;
constexpr SampleTime kLead = 12345;

struct Air {
    double snr_db = 40.0;
    double cfo_hz = 0.0;
    std::optional<sim::FadingProfile> fading = std::nullopt;
    std::uint64_t seed = 1;
};

// A dual chirp kLead samples into the stream, through a simulated path and receiver, then enough
// quiet for the detector to report it.
std::vector<float> received(const Air& air) {
    std::vector<std::complex<double>> analytic(static_cast<std::size_t>(kLead));
    for (const bool up : {true, false}) {
        for (const dsp::Complex& sample : chirpSweep(kWideChirp, up))
            analytic.push_back(kAmplitude * std::complex<double>(sample));
        analytic.resize(analytic.size() +
                        static_cast<std::size_t>(samplesFromSeconds(kWideChirp.gap_s)));
    }
    analytic.resize(analytic.size() + static_cast<std::size_t>(2.0 * kSampleRateHz));
    const sim::Random random(air.seed);
    sim::PathConfig path_config;
    path_config.gain = sim::pathGainForSnr(air.snr_db, kAmplitude, kNoiseSigma);
    path_config.fading = air.fading;
    path_config.dial_offset_hz = air.cfo_hz;
    sim::Path path(path_config, random);
    std::vector<float> audio(analytic.size());
    path.process(analytic, audio);
    sim::ReceiverConfig receiver_config;
    receiver_config.noise_sigma = kNoiseSigma;
    sim::Receiver receiver(receiver_config, random);
    for (float& sample : audio)
        sample = receiver.step(sample, false);
    return audio;
}

std::vector<ChirpDetection> detect(const std::vector<float>& audio) {
    ChirpDetector detector(kWideChirp, 1.0);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    return found;
}

double startOf(const ChirpDetection& detection) {
    return static_cast<double>(detection.start) + detection.start_fraction;
}

}  // namespace

ULTRA_TEST(chirpThresholdFollowsTheFalseAlarmBudget) {
    // One false sweep an hour over a 2500 Hz band: -ln(1 / (3600 * 2500)) = 16.0.
    CHECK_NEAR(ChirpDetector(kWideChirp, 1.0).threshold(), 16.0, 0.05);
    CHECK_NEAR(ChirpDetector(kWideChirp, 10.0).threshold(), 16.0 - std::log(10.0), 0.05);
}

ULTRA_TEST(chirpGivesTimingAndCfoAcrossTheRange) {
    for (const double cfo : {-100.0, -37.5, 0.0, 7.3, 100.0}) {
        const std::vector<ChirpDetection> found = detect(received({.cfo_hz = cfo}));
        CHECK(found.size() == 1);
        if (found.size() != 1) continue;
        CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 0.1);
        CHECK_NEAR(found[0].cfo_hz, cfo, 0.02);
    }
}

ULTRA_TEST(chirpIsFoundAtLowSnr) {
    // About the Cramer-Rao bound at -12 dB: 0.6 samples of timing, 0.06 Hz of CFO; five times
    // that, plus the parabola's bias.
    int missed = 0;
    for (std::uint64_t seed = 1; seed <= 10; ++seed) {
        const std::vector<ChirpDetection> found =
            detect(received({.snr_db = -12.0, .cfo_hz = 23.0, .seed = seed}));
        if (found.size() != 1) {
            ++missed;
            continue;
        }
        CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 3.0);
        CHECK_NEAR(found[0].cfo_hz, 23.0, 0.3);
    }
    CHECK(missed == 0);
}

// At -8 dB the first sidelobe (0.05 of the peak, 29 samples early) with the noise passed the
// tenth on about 5 % of sweeps: a chirp 15 samples early with 1.5 Hz of CFO. Seed 2 did.
ULTRA_TEST(aSidelobeIsNotTakenForAnEarlierPath) {
    for (std::uint64_t seed = 1; seed <= 30; ++seed) {
        const std::vector<ChirpDetection> found =
            detect(received({.snr_db = -8.0, .cfo_hz = 23.0, .seed = seed}));
        CHECK(found.size() == 1);
        if (found.size() != 1) continue;
        CHECK_NEAR(startOf(found[0]), static_cast<double>(kLead), 3.0);
        CHECK_NEAR(found[0].cfo_hz, 23.0, 0.3);
    }
}

ULTRA_TEST(chirpIsNotFoundInNoise) {
    sim::Random random(3);
    std::vector<float> noise(static_cast<std::size_t>(60.0 * kSampleRateHz));
    for (float& sample : noise)
        sample = static_cast<float>(random.gaussian());
    CHECK(detect(noise).empty());
}

// A keyed receiver hears digital silence: beside a loud signal it must read nothing, though the
// filters' rounding there is all the window holds.
ULTRA_TEST(chirpIsNotFoundBesideDigitalSilence) {
    sim::Random random(4);
    std::vector<float> audio;
    for (int burst = 0; burst < 3; ++burst) {
        audio.resize(audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0f);
        for (int n = 0; n < static_cast<int>(0.5 * kSampleRateHz); ++n)
            audio.push_back(static_cast<float>(0.3 * random.gaussian()));
    }
    audio.resize(audio.size() + static_cast<std::size_t>(2.0 * kSampleRateHz), 0.0f);
    CHECK(detect(audio).empty());
}

// On fading both sweeps time the earliest path. When it fades below a tenth of the strongest in
// one sweep only, the pair reads a phantom CFO: the delay spread's tau k / 2 (2.4 Hz on Moderate,
// 4.8 on Poor), plus the paths' own Doppler.
ULTRA_TEST(chirpCfoStaysInsideThePhantomBound) {
    for (const sim::FadingProfile profile : {sim::kItuModerate, sim::kItuPoor}) {
        const double bound =
            profile.delay_s * kWideChirp.sweepRateHzPerS() / 2.0 + profile.spread_hz;
        int found_count = 0;
        for (std::uint64_t seed = 1; seed <= 10; ++seed) {
            const std::vector<ChirpDetection> found = detect(
                received({.snr_db = 20.0, .cfo_hz = -40.0, .fading = profile, .seed = seed}));
            if (found.size() != 1) continue;
            ++found_count;
            CHECK(std::abs(found[0].cfo_hz + 40.0) <= bound);
        }
        CHECK(found_count == 10);
    }
}

}  // namespace ultra::sync
