#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include "base/units.hpp"
#include "check.hpp"
#include "sim/random.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"

namespace ultra::sync {

ULTRA_TEST(dualChirpHasItsGeometry) {
    const std::vector<float> chirp = dualChirp(kWideChirp, 0.5);
    CHECK(static_cast<SampleTime>(chirp.size()) == 2 * sweepSpacingSamples(kWideChirp));
    CHECK(sweepSpacingSamples(kWideChirp) == 28800);
    float peak = 0.0f;
    for (const float sample : chirp)
        peak = std::max(peak, std::abs(sample));
    CHECK_NEAR(peak, 0.5, 1e-4);
    // Silent in the gaps, and ramped at the sweep's ends.
    CHECK(chirp[static_cast<std::size_t>(sweepSamples(kWideChirp)) + 10] == 0.0f);
    CHECK(std::abs(chirp[0]) < 0.001f);
}

// Each band's Short chirp is its chirp's band at a quarter of the sweep, its gaps the noise
// reading's least (chirp_level.hpp): 0.378 s in all wideband, 0.628 s at 500 Hz.
ULTRA_TEST(aShortChirpIsAQuarterOfItsBandsSweep) {
    CHECK(&chirpOf(Band::Wide, ChirpLength::Full) == &kWideChirp);
    CHECK(&chirpOf(Band::Narrow, ChirpLength::Full) == &kNarrowChirp);
    CHECK(&chirpOf(Band::Wide, ChirpLength::Short) == &kWideShortChirp);
    CHECK(&chirpOf(Band::Narrow, ChirpLength::Short) == &kNarrowShortChirp);
    bool refused = false;
    try {
        (void)chirpOf(static_cast<Band>(7), ChirpLength::Short);
    } catch (const std::invalid_argument&) {
        refused = true;
    }
    CHECK(refused);
    CHECK(kWideShortChirp.low_hz == kWideChirp.low_hz &&
          kWideShortChirp.high_hz == kWideChirp.high_hz);
    CHECK(sweepSamples(kWideShortChirp) * 4 == sweepSamples(kWideChirp));
    CHECK(2 * sweepSpacingSamples(kWideShortChirp) == 18144);  // 0.378 s
    CHECK(kNarrowShortChirp.low_hz == kNarrowChirp.low_hz &&
          kNarrowShortChirp.high_hz == kNarrowChirp.high_hz);
    CHECK(sweepSamples(kNarrowShortChirp) * 4 == sweepSamples(kNarrowChirp));
    CHECK(2 * sweepSpacingSamples(kNarrowShortChirp) == 30144);  // 0.628 s
    // Four times the sweep rate: four times the phantom a path switch can fake.
    CHECK_NEAR(phantomBoundHz(kWideShortChirp), 4.0 * phantomBoundHz(kWideChirp), 1e-9);
}

// The statistic's noise law, which sets every threshold: S * TB exponential with mean 1.
ULTRA_TEST(chirpStatisticIsExponentialOnNoise) {
    ChirpCorrelator correlator(kWideChirp);
    sim::Random random(11);
    const auto settle = static_cast<int>(3.0 * kSampleRateHz);
    const auto total = settle + static_cast<int>(20.0 * kSampleRateHz);
    // Samples a peak width apart (fs / B) are nearly independent.
    const auto stride = static_cast<int>(std::ceil(kSampleRateHz / correlator.noiseBandwidthHz()));
    double sum = 0.0;
    int count = 0;
    int above = 0;
    for (int n = 0; n < total; ++n) {
        const ChirpStatistic statistic = correlator.step(static_cast<float>(random.gaussian()));
        if (n < settle || n % stride != 0) continue;
        for (const double value : {statistic.up, statistic.down}) {
            sum += value;
            ++count;
            above += value > 4.6 ? 1 : 0;  // e^-4.6 = 1 %
        }
    }
    // The band filter is flat over the sweep's 2400 Hz and falls off within 100 Hz outside it.
    CHECK(correlator.noiseBandwidthHz() > 2400.0 && correlator.noiseBandwidthHz() < 2500.0);
    CHECK_NEAR(correlator.timeBandwidth(), 0.5 * correlator.noiseBandwidthHz(), 1e-9);
    CHECK_NEAR(sum / count, 1.0, 0.05);
    CHECK_NEAR(static_cast<double>(above) / count, 0.01, 0.003);
}

// A clean sweep at any level gives S * TB = TB at its start, and the same at every level.
ULTRA_TEST(chirpStatisticReadsNoAbsoluteLevel) {
    for (const double amplitude : {1e-4, 1.0, 1e3}) {
        ChirpCorrelator correlator(kWideChirp);
        std::vector<float> audio(4800, 0.0f);
        const std::vector<float> chirp = dualChirp(kWideChirp, amplitude);
        audio.insert(audio.end(), chirp.begin(), chirp.end());
        audio.resize(audio.size() + 96000, 0.0f);
        double best = 0.0;
        SampleTime at = 0;
        for (const float sample : audio) {
            const ChirpStatistic statistic = correlator.step(sample);
            if (statistic.up > best) {
                best = statistic.up;
                at = statistic.position;
            }
        }
        CHECK(at == 4800);
        CHECK_NEAR(best / correlator.timeBandwidth(), 1.0, 0.05);
    }
}

}  // namespace ultra::sync
