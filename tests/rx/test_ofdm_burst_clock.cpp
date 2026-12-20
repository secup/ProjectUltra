#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <span>

#include "check.hpp"
#include "ofdm_burst_air.hpp"
#include "phy/ofdm.hpp"
#include "rx/ofdm_burst_reader.hpp"
#include "sync/clock_tracker.hpp"

namespace ultra::rx {

// At 2 / epsilon samples per step, half a sample of drift per step gives a slope of
// epsilon / 4. Eight exact lines clear the timing floor, but adding the slope to 1
// rounds back to 1. These synthetic spacings exceed any on-air burst.
ULTRA_TEST(clockSignificanceSelectsTheWindowAtUnitRatio) {
    constexpr double kStep = 2.0 / std::numeric_limits<double>::epsilon();
    constexpr std::array<sync::ClockPoint, 3> kLine{{{0.0, 0.0}, {kStep, 0.5}, {2 * kStep, 1.0}}};
    const auto& g = phy::kWideOfdm;
    const auto expected = burst_test::burstExpectation(
        g, sync::ChirpOrder::UpDown, 2,
        [](std::span<const std::uint8_t>, const fec::CodeSpec&) { return false; });
    const auto decoder = prepareOfdmBurst(expected, sync::kWideChirp);
    CHECK(decoder != nullptr);
    if (!decoder) return;
    const sync::ChirpDetection anchor{
        .start = 0, .start_fraction = 0.0, .cfo_hz = 0.0, .strength = 1.0, .order = expected.order};
    sync::ClockTracker tracker;
    const auto check = [&](std::size_t advance) {
        CHECK(tracker.ratio() == 1.0);
        OfdmBurstReader reader(decoder, OfdmAnchor{.chirp = anchor},
                               {.ratio = tracker.ratio(), .significant = tracker.significant()}, 0);
        // A missing first slot exposes the next FFT window via the history boundary.
        const auto descriptor = reader.next({}, 0, true);
        CHECK(descriptor && descriptor->kind == RxEventKind::DescriptorLost);
        const auto first = reader.next({}, 0, true);
        CHECK(first && first->kind == RxEventKind::FrameFailed);
        if (!first) return;
        CHECK(reader.keepFrom() ==
              first->evidence.end + static_cast<SampleTime>(g.cp_samples - advance));
    };
    CHECK(!tracker.significant());
    check(phy::defaultOfdmAdvance(g));
    for (std::size_t n = 0; n < sync::ClockTracker::kWindowBursts; ++n)
        tracker.addBurst(kLine);
    CHECK(tracker.significant());
    check(phy::centredAdvance(g));
}

}  // namespace ultra::rx
