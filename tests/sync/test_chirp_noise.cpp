#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/chirp_detector.hpp"
#include "sync/chirp_noise.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

namespace {

constexpr SampleTime kSpread = 240;  // the detector's 5 ms

std::vector<float> noise(double seconds, std::uint64_t seed) {
    sim::Random random = sim::Random(seed).child("noise-only");
    std::vector<float> audio(static_cast<std::size_t>(seconds * kSampleRateHz));
    for (float& sample : audio)
        sample = static_cast<float>(random.gaussian());
    return audio;
}

struct Clusters {
    int up = 0;
    int down = 0;
};

// Clusters of each sweep's statistic above `level` in `audio`.
Clusters clustersIn(const ChirpGeometry& geometry, const std::vector<float>& audio, double level) {
    ChirpCorrelator correlator(geometry);
    SweepTracker up(level, kSpread);
    SweepTracker down(level, kSpread);
    Clusters counted;
    for (const float sample : audio) {
        const ChirpStatistic statistic = correlator.step(sample);
        counted.up += up.step(statistic.position, statistic.up) ? 1 : 0;
        counted.down += down.step(statistic.position, statistic.down) ? 1 : 0;
    }
    return counted;
}

// Each sweep's clusters above `level` in `audio` no more than Rice's rate allows (Poisson: three
// standard deviations over it); where `crossings_are_many`, not under half of it either.
void checkCrossings(const std::vector<float>& audio, double level, bool crossings_are_many) {
    const double seconds = static_cast<double>(audio.size()) / kSampleRateHz;
    const double expected = sweepCrossingRate(kWideChirp, level) * seconds;
    const double ceiling = expected + 3.0 * std::sqrt(expected) + 1.0;
    const Clusters counted = clustersIn(kWideChirp, audio, level);
    CHECK(counted.up <= ceiling);
    CHECK(counted.down <= ceiling);
    if (!crossings_are_many) return;
    CHECK(counted.up >= expected / 2.0);
    CHECK(counted.down >= expected / 2.0);
}

}  // namespace

// Each sweep's level puts kPartnerNoiseProbability of noise in the pair window, and the pair's
// the budget; the two-sweep minimum the detector used alone (16 each) sat at 0.0009 an hour.
ULTRA_TEST(theThresholdsFollowFromTheNoiseLaw) {
    for (const ChirpGeometry& geometry : {kWideChirp, kNarrowChirp}) {
        const double window = pairWindowSeconds(geometry);
        const ChirpThresholds levels = chirpThresholds(geometry, window, kFalseChirpsPerHour);
        CHECK_NEAR(sweepCrossingRate(geometry, levels.sweep) * window, kPartnerNoiseProbability,
                   1e-9);
        CHECK_NEAR(falseChirpRate(geometry, window, levels.sweep, levels.pair), kFalseChirpsPerHour,
                   1e-9);
        CHECK(levels.pair > 2.0 * levels.sweep);
        CHECK(falseChirpRate(geometry, window, 16.004, 32.008) < 1e-3);
        const ChirpDetector detector(geometry, kFalseChirpsPerHour);
        CHECK_NEAR(detector.threshold(), levels.sweep, 1e-9);
        CHECK_NEAR(detector.pairThreshold(), levels.pair, 1e-9);
    }
    const ChirpThresholds wide = chirpThresholds(kWideChirp, pairWindowSeconds(kWideChirp), 0.01);
    CHECK_NEAR(wide.sweep, 11.26, 0.01);
    CHECK_NEAR(wide.pair, 31.88, 0.01);
    const ChirpThresholds narrow =
        chirpThresholds(kNarrowChirp, pairWindowSeconds(kNarrowChirp), 0.01);
    CHECK_NEAR(narrow.sweep, 11.87, 0.01);
    CHECK_NEAR(narrow.pair, 30.57, 0.01);
}

// Noise crosses a sweep's level no more often than Rice's rate says, at the detector's own level
// and at one where crossings are many, and there not under half of it: the law is the
// detector's, a bound only because clusters merge within 5 ms and the ramps narrow the spectrum
// (measured 512 up and 540 down at 8 against 559; 17 and 24 at 11.26 against 25.5). Four minutes
// of noise, both sweeps.
ULTRA_TEST(noiseCrossesASweepLevelNoMoreOftenThanRice) {
    const std::vector<float> audio = noise(test::kMeasuringBuild ? 240.0 : 30.0, 56601);
    checkCrossings(audio, 8.0, true);
    checkCrossings(audio, ChirpDetector(kWideChirp, kFalseChirpsPerHour).threshold(), false);
}

// Pairs at levels where noise makes them by the dozen: no more than the pair law allows, and not
// under a quarter of it, so the law that prices the production thresholds (0.01 an hour) is the
// detector's (measured 45 against 92 here). Then the production detector on the same noise: none.
ULTRA_TEST(noiseMakesNoMoreFalseChirpsThanTheirLaw) {
    const double seconds = test::kMeasuringBuild ? 240.0 : 30.0;
    const std::vector<float> audio = noise(seconds, 56602);
    const ChirpThresholds low{.sweep = 7.0, .pair = 19.0};
    const double expected =
        falseChirpRate(kWideChirp, pairWindowSeconds(kWideChirp), low.sweep, low.pair) * seconds /
        3600.0;
    ChirpDetector loose(kWideChirp, low);
    ChirpDetector production(kWideChirp, kFalseChirpsPerHour);
    std::vector<ChirpDetection> found;
    std::vector<ChirpDetection> none;
    loose.push(audio, found);
    loose.finish(found);
    production.push(audio, none);
    production.finish(none);
    const double counted = static_cast<double>(found.size());
    CHECK(counted <= expected + 3.0 * std::sqrt(expected) + 1.0);
    if (test::kMeasuringBuild) CHECK(counted >= expected / 4.0);
    CHECK(none.empty());
}

}  // namespace ultra::sync
