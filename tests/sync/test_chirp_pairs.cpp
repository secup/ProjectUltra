// Winning chirp pairs across push boundaries and at the end of a recording.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>
#include <vector>

#include "check.hpp"
#include "chirp_air.hpp"
#include "sim/random.hpp"
#include "sync/chirp_detector.hpp"

namespace ultra::sync {

namespace {

void addChirp(std::vector<float>& audio, const ChirpGeometry& g, SampleTime start,
              ChirpOrder order) {
    const auto signal = dualChirp(g, 0.5, order);
    std::ranges::copy(signal, audio.begin() + start);
}

// A single push spanning multiple detection windows has the same result sample by sample.
void checkLongPush(const ChirpGeometry& g, ChirpOrder order) {
    ChirpDetector block(g, 1.0);
    ChirpDetector stream(g, 1.0);
    const SampleTime lead = block.reportLag();
    std::vector<float> audio(static_cast<std::size_t>(3 * lead));
    addChirp(audio, g, lead, order);
    sim::Random noise(310);
    for (float& sample : audio)
        sample += static_cast<float>(0.01 * noise.gaussian());
    std::vector<ChirpDetection> whole, each;
    block.push(audio, whole);
    for (const float& sample : audio)
        stream.push(std::span(&sample, 1), each);
    CHECK(whole.size() == 1 && each.size() == 1);
    if (whole.size() != 1 || each.size() != 1) return;
    CHECK(whole.front().order == order && each.front().order == order);
    CHECK(whole.front().start == each.front().start);
    CHECK(std::llround(test::startOf(whole.front())) == lead);
    CHECK(whole.front().start_fraction == each.front().start_fraction);
    CHECK(whole.front().cfo_hz == each.front().cfo_hz);
    CHECK(whole.front().strength == each.front().strength);
}

}  // namespace

ULTRA_TEST(chirpDetectionIsIndependentOfPushSize) {
    checkLongPush(kWideChirp, ChirpOrder::UpDown);
    checkLongPush(kNarrowChirp, ChirpOrder::DownUp);
}

ULTRA_TEST(oppositeSweepsPeakingTogetherAreDistinct) {
    const auto& g = kWideChirp;
    auto audio = dualChirp(g, 0.4, ChirpOrder::UpDown);
    const auto reverse = dualChirp(g, 0.4, ChirpOrder::DownUp);
    for (std::size_t n = 0; n < audio.size(); ++n)
        audio[n] += reverse[n];
    ChirpDetector detector(g, 1.0);
    audio.resize(audio.size() + static_cast<std::size_t>(detector.reportLag()));
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    CHECK(found.size() == 2);
    if (found.size() != 2) return;
    CHECK(found.front().order != found.back().order);
    CHECK(std::llround(test::startOf(found.front())) == std::llround(test::startOf(found.back())));
}

ULTRA_TEST(finishReportsAPendingChirpOnlyOnce) {
    const auto& g = kWideChirp;
    ChirpDetector detector(g, 1.0);
    constexpr SampleTime kStart = 1000;
    // Allow both sweep trackers to close while the pair can still be challenged.
    const SampleTime end =
        kStart + sweepSpacingSamples(g) + ChirpCorrelator(g).lag() + 4 * kChirpMargin;
    std::vector<float> audio(static_cast<std::size_t>(end));
    addChirp(audio, g, kStart, ChirpOrder::UpDown);
    std::vector<ChirpDetection> found;
    detector.push(audio, found);
    CHECK(found.empty());
    detector.finish(found);
    detector.finish(found);
    CHECK(found.size() == 1);
    if (found.size() != 1) return;
    CHECK(found.front().order == ChirpOrder::UpDown);
    CHECK(std::llround(test::startOf(found.front())) == kStart);
}

}  // namespace ultra::sync
