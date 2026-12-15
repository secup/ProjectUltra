#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "check.hpp"
#include "sim/random.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

bool identical(double left, double right) {
    return std::bit_cast<std::uint64_t>(left) == std::bit_cast<std::uint64_t>(right);
}

bool same(const ChirpDetection& a, const ChirpDetection& b) {
    return a.start == b.start && a.order == b.order &&
           identical(a.start_fraction, b.start_fraction) && identical(a.cfo_hz, b.cfo_hz) &&
           identical(a.strength, b.strength);
}

void addChirp(std::vector<float>& audio, const ChirpGeometry& g, SampleTime start,
              ChirpOrder order) {
    const auto signal = dualChirp(g, 0.5, order);
    std::ranges::copy(signal, audio.begin() + start);
}

// Put a peak exactly at a ring wrap. The reference retains every lag without
// wrapping, including negative positions before the filter's latency elapses.
void verifyWindow(const ChirpGeometry& g, ChirpOrder order) {
    ChirpCorrelator reference(g);
    ChirpDetector plain(g, kFalseChirpsPerHour);
    std::array<ChirpEvidence, 1> slots{};
    ChirpDetector recorder(g, kFalseChirpsPerHour, slots);
    CHECK(plain.reportLag() == recorder.reportLag());
    const SampleTime length = plain.reportLag() - reference.lag() + 2 * kChirpMargin + 1;
    const SampleTime lead = 2 * length - reference.lag();
    std::vector<float> audio(static_cast<std::size_t>(lead + plain.reportLag() + length));
    addChirp(audio, g, lead, order);
    sim::Random noise(310);
    for (float& sample : audio)
        sample += static_cast<float>(0.01 * noise.gaussian());
    std::vector<ChirpDetection> expected, actual;
    plain.push(audio, expected);
    recorder.push(audio, actual);
    CHECK(plain.captured().empty() && plain.droppedCaptures() == 0);
    CHECK(actual.size() == 1 && expected.size() == 1 && recorder.captured().size() == 1);
    if (actual.size() != 1 || expected.size() != 1 || recorder.captured().size() != 1) return;
    const auto& evidence = recorder.captured().front();
    CHECK(same(actual.front(), expected.front()));
    CHECK(same(evidence.detection, expected.front()));
    CHECK(evidence.detection.order == order);
    CHECK(evidence.up_position ==
          lead + (order == ChirpOrder::UpDown ? 0 : sweepSpacingSamples(g)));
    CHECK(evidence.down_position ==
          lead + (order == ChirpOrder::DownUp ? 0 : sweepSpacingSamples(g)));
    std::vector<ChirpCorrelations> all(audio.size());
    for (std::size_t i = 0; i < audio.size(); ++i)
        reference.step(audio[i], &all[i]);
    const auto start = [&](SampleTime peak) {
        return static_cast<std::size_t>(peak + reference.lag() - kChirpMargin);
    };
    for (std::size_t i = 0; i < evidence.up.size(); ++i) {
        CHECK(evidence.up[i] == all.at(start(evidence.up_position) + i).up);
        CHECK(evidence.down[i] == all.at(start(evidence.down_position) + i).down);
    }
}

}  // namespace

ULTRA_TEST(winningPairRetainsBothComplexWindowsAcrossWrapAndLongPush) {
    verifyWindow(kWideChirp, ChirpOrder::UpDown);
    verifyWindow(kNarrowChirp, ChirpOrder::DownUp);
}

ULTRA_TEST(fullCaptureDropsOnlyEvidenceAndClearingKeepsTheLiveHistory) {
    const auto& g = kWideChirp;
    std::array<ChirpEvidence, 1> slots{};
    ChirpDetector recorder(g, kFalseChirpsPerHour, slots);
    ChirpDetector plain(g, kFalseChirpsPerHour);
    const SampleTime apart = plain.reportLag() + sweepSpacingSamples(g);
    std::vector<float> audio(static_cast<std::size_t>(4 * apart));
    addChirp(audio, g, 2000, ChirpOrder::DownUp);
    addChirp(audio, g, 2000 + apart, ChirpOrder::UpDown);
    addChirp(audio, g, 2000 + 2 * apart, ChirpOrder::DownUp);
    std::vector<ChirpDetection> expected, actual;
    plain.push(audio, expected);
    const auto cut = static_cast<std::size_t>(2000 + 2 * apart + sweepSpacingSamples(g));
    for (const float& sample : std::span(audio).first(cut))
        recorder.push(std::span(&sample, 1), actual);
    CHECK(recorder.captured().size() == 1 && recorder.droppedCaptures() == 1);
    CHECK(actual.size() == 2 && same(slots.front().detection, actual.front()));
    recorder.clearCapture();
    CHECK(recorder.captured().empty() && recorder.droppedCaptures() == 0);
    recorder.push(std::span(audio).subspan(cut), actual);
    CHECK(recorder.captured().size() == 1 && recorder.droppedCaptures() == 0);
    CHECK(actual.size() == 3 && same(slots.front().detection, actual.back()));
    CHECK(std::ranges::equal(actual, expected, same));
}

ULTRA_TEST(oppositeSweepsPeakingTogetherAreDistinct) {
    const auto& g = kWideChirp;
    auto audio = dualChirp(g, 0.4, ChirpOrder::UpDown);
    const auto reverse = dualChirp(g, 0.4, ChirpOrder::DownUp);
    for (std::size_t n = 0; n < audio.size(); ++n)
        audio[n] += reverse[n];
    std::array<ChirpEvidence, 2> slots{};
    ChirpDetector recorder(g, kFalseChirpsPerHour, slots);
    audio.resize(audio.size() + static_cast<std::size_t>(recorder.reportLag()));
    std::vector<ChirpDetection> found;
    recorder.push(audio, found);
    CHECK(found.size() == 2 && recorder.captured().size() == 2);
    if (found.size() != 2 || recorder.captured().size() != 2) return;
    CHECK(found.front().order != found.back().order);
    CHECK(slots.front().up_position == slots.back().down_position);
    CHECK(slots.front().down_position == slots.back().up_position);
    CHECK(same(slots.front().detection, found.front()));
    CHECK(same(slots.back().detection, found.back()));
}

ULTRA_TEST(finishCapturesAPendingPairAtItsRealLagsOnlyOnce) {
    const auto& g = kWideChirp;
    std::array<ChirpEvidence, 1> slots{};
    ChirpDetector recorder(g, kFalseChirpsPerHour, slots);
    ChirpDetector plain(g, kFalseChirpsPerHour);
    constexpr SampleTime kStart = 1000;
    const SampleTime end =
        kStart + sweepSpacingSamples(g) + ChirpCorrelator(g).lag() + 4 * kChirpMargin;
    std::vector<float> audio(static_cast<std::size_t>(end));
    addChirp(audio, g, kStart, ChirpOrder::UpDown);
    std::vector<ChirpDetection> expected, actual;
    plain.push(audio, expected);
    recorder.push(audio, actual);
    CHECK(actual.empty() && recorder.captured().empty());
    plain.finish(expected);
    recorder.finish(actual);
    recorder.finish(actual);
    CHECK(actual.size() == 1 && std::ranges::equal(actual, expected, same));
    CHECK(recorder.captured().size() == 1 && recorder.droppedCaptures() == 0);
    CHECK(slots.front().up_position == kStart);
    CHECK(slots.front().down_position == kStart + sweepSpacingSamples(g));
    // The band filter takes the positive half of a real 0.5-amplitude sweep.
    const auto expected_peak = 0.25 * static_cast<double>(sweepSamples(g));
    CHECK_NEAR(slots.front().up[kChirpMargin].real(), expected_peak, 0.04 * expected_peak);
    CHECK_NEAR(slots.front().down[kChirpMargin].real(), expected_peak, 0.04 * expected_peak);
}

}  // namespace ultra::sync
