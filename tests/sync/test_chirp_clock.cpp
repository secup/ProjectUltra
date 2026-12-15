#include <cmath>
#include <cstddef>
#include <vector>

#include "base/sample_time.hpp"
#include "base/units.hpp"
#include "check.hpp"
#include "dsp/resampler.hpp"
#include "sim/card.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

// A lead outside the calibration grid (sync.md), so the peaks fall at other sample fractions.
constexpr double kLeadS = 0.75;

// Resample the entire pair, including its gap. No dial error, noise, paths or payload.
std::vector<ChirpDetection> hearPair(const ChirpGeometry& geometry, ChirpOrder order,
                                     double ratio) {
    const auto lead = static_cast<std::size_t>(samplesFromSeconds(kLeadS));
    const std::vector<float> chirp = dualChirp(geometry, 0.5, order);
    std::vector<float> played(lead, 0.0F);
    played.insert(played.end(), chirp.begin(), chirp.end());
    dsp::Resampler card(sim::kCardResampler, kSampleRateHz, 1.0 / ratio);
    std::vector<float> heard;
    card.process(played, heard);
    ChirpDetector detector(geometry, kFalseChirpsPerHour);
    const auto start = static_cast<SampleTime>(std::ceil(static_cast<double>(lead) * ratio));
    heard.resize(static_cast<std::size_t>(start + detector.reportLag() + 1), 0.0F);
    std::vector<ChirpDetection> found;
    detector.push(heard, found);
    return found;
}

// The clock lowers the centre frequency by fc * epsilon and stretches the spacing by
// P * epsilon. Only the spacing term changes sign with order. In the independent sweep in
// sync.md the largest residual from this first-order law, including interpolation, was
// 0.0004623 Hz. Round up to one significant digit. This is a noiseless raw-lock check.
void checkClockBias(const ChirpGeometry& geometry, ChirpOrder order, int ppm,
                    double timing_tolerance_samples) {
    constexpr double kResidualHz = 0.0005;
    const double epsilon = static_cast<double>(ppm) * 1e-6;
    const auto found = hearPair(geometry, order, 1.0 + epsilon);
    CHECK(found.size() == 1);
    if (found.size() != 1) return;
    CHECK(found.front().order == order);
    const double centre_hz = (geometry.low_hz + geometry.high_hz) / 2.0;
    const double spacing_s = geometry.sweep_s + geometry.gap_s;
    const double spacing_hz = geometry.sweepRateHzPerS() * spacing_s / 2.0;
    const double sign = order == ChirpOrder::UpDown ? 1.0 : -1.0;
    const double predicted_hz = (sign * spacing_hz - centre_hz) * epsilon;
    CHECK_NEAR(found.front().cfo_hz, predicted_hz, kResidualHz);
    const double truth = static_cast<double>(samplesFromSeconds(kLeadS)) * (1.0 + epsilon);
    const double predicted_start =
        truth + kSampleRateHz * (spacing_s + geometry.sweep_s) * epsilon / 2.0;
    const double start = static_cast<double>(found.front().start) + found.front().start_fraction;
    CHECK_NEAR(start, predicted_start, timing_tolerance_samples);
    CHECK_NEAR(chirpStartAtRatio(found.front(), geometry, 1.0 + epsilon), truth,
               timing_tolerance_samples);
    CHECK(chirpStartAtRatio(found.front(), geometry, 1.0) == start);
}

}  // namespace

// The same calibration's largest timing errors were 0.0040014 and 0.024627 samples
// (wide and narrow, rounded up). Round each up to one significant digit for the test.
ULTRA_TEST(theChirpClockBiasInCfoAndStart) {
    constexpr double kWideToleranceSamples = 0.005;
    constexpr double kNarrowToleranceSamples = 0.03;
    for (const ChirpOrder order : {ChirpOrder::UpDown, ChirpOrder::DownUp}) {
        for (const int ppm : {-200, -100, 0, 100, 200}) {
            checkClockBias(kWideChirp, order, ppm, kWideToleranceSamples);
            checkClockBias(kNarrowChirp, order, ppm, kNarrowToleranceSamples);
        }
    }
}

}  // namespace ultra::sync
