#include <cstddef>
#include <cstdint>
#include <utility>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "dsp/fft.hpp"
#include "lts_null/window.hpp"
#include "phy/ofdm.hpp"
#include "sync/lts_scene.hpp"

namespace ultra::ltsnull {
namespace {

struct Echo {
    std::vector<dsp::Complex> stream;
    SampleTime first;
    SampleTime peak;
};

// The endpoint scenes from the block scanner tests. Use the production threshold even for
// these short windows so the shoulder at the last budgeted peak faces the same test.
Echo echo(float first_gain, double snr_db, std::uint64_t seed) {
    constexpr std::size_t kStart = 7600;
    const auto frame = sync::test::descriptorAudio(9);
    sync::test::Scene scene{
        .audio = std::vector<float>(18000, 0.0F), .snr_db = snr_db, .seed = seed};
    sync::test::place(scene.audio, frame, kStart, first_gain);
    sync::test::place(scene.audio, frame, kStart + phy::kDesignDelaySamples, 0.636F);
    std::size_t delay = 0;
    auto stream = sync::test::analyticOf(scene, 0.0, delay);
    const auto first = static_cast<SampleTime>(kStart + delay);
    return {std::move(stream), first, first + static_cast<SampleTime>(phy::kDesignDelaySamples)};
}

ULTRA_TEST(anAbsentFirstPathRetainsTheSupportedEndpointPeak) {
    const auto search = nullSearch(phy::kWideOfdm, 1e-3);
    const auto e = echo(0.0F, 12.0, 80);
    const auto open = search.find(e.stream, 0, 0.0, 0, e.peak + 1).candidates;
    CHECK(open.size() == 1 && open.front().peak == e.peak + 1);
    const auto counts = countWindow(search, e.stream, 0.0, 0, e.first);
    CHECK(counts.crossings > 0);
    CHECK(counts.retained == 1);
    CHECK(counts.reads == 1);
}

ULTRA_TEST(aShoulderBelowTheWindowThresholdGivesNoPeakOrRead) {
    const auto search = nullSearch(phy::kWideOfdm, 1e-3);
    // At this SNR the adjacent samples straddle the reply threshold with about equal margin.
    const auto e = echo(0.57F, -2.45, 1332);
    const auto pair = search.statistic(e.stream, 0, 0.0);
    const auto p = static_cast<std::size_t>(e.peak);
    CHECK(pair[p] < search.threshold() && pair[p + 1] > search.threshold());
    const auto counts = countWindow(search, e.stream, 0.0, 0, e.first);
    CHECK(counts.crossings == 0);
    CHECK(counts.retained == 0);
    CHECK(counts.reads == 0);
    const auto extended = countWindow(search, e.stream, 0.0, 0, e.first + 1);
    CHECK(extended.crossings == 1);
    CHECK(extended.retained == 1);
    CHECK(extended.reads == 1);
}

ULTRA_TEST(aPeakAtTheFirstStartCanHaveAnEarlierOrigin) {
    const auto search = nullSearch(phy::kWideOfdm, 1e-3);
    const auto e = echo(0.45F, 12.0, 80);
    const auto end = e.peak + 500;
    const auto found = search.find(e.stream, 0, 0.0, 0, end).candidates;
    CHECK(found.size() == 1 && found.front().origin == e.first && found.front().peak == e.peak);
    const auto counts = countWindow(search, e.stream, 0.0, e.peak, end);
    CHECK(counts.retained == 1);
    CHECK(counts.reads == 0);
    CHECK(countWindow(search, e.stream, 0.0, e.peak + 1, end).retained == 0);
}

}  // namespace
}  // namespace ultra::ltsnull
