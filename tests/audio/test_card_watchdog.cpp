// A card whose periods stopped, seen without a card: its delivered-period count against a clock.
// The Canada rig's unplugged USB card stopped every callback, so nothing inside one could count
// the loss and the station reported a clean run (mac dev, 2026-12-13).

#include <cstdint>

#include "audio/card_watchdog.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"

namespace ultra::audio {

ULTRA_TEST(theStallBoundIsFourPeriodsTheBufferingAndAPoll) {
    // 480-sample periods, 3 buffered each way, polled every 50 ms: 1920 + 1440 + 2400.
    CHECK(cardStallBound(480, 1440, 2400) == 5760);
}

ULTRA_TEST(aCardThatKeepsDeliveringNeverStalls) {
    CardWatchdog watchdog(48000, 5760);
    std::uint64_t delivered = 0;
    for (SampleTime now = 0; now < 480000; now += 2400) {
        delivered += 5;  // 2400 samples' worth of 480-sample periods
        CHECK(!watchdog.stalled(delivered, now));
    }
}

ULTRA_TEST(aCardThatStopsStallsPastTheBoundAndStaysStalled) {
    CardWatchdog watchdog(48000, 5760);
    CHECK(!watchdog.stalled(10, 1000));
    CHECK(!watchdog.stalled(10, 1000 + 5760));  // at the bound: not yet
    CHECK(watchdog.stalled(10, 1000 + 5761));
    CHECK(watchdog.lastProgress() == 1000);
    // The replugged card's periods do not bring the station's clock back: still stalled.
    CHECK(watchdog.stalled(11, 9000));
    CHECK(watchdog.stalled(12, 9480));
}

ULTRA_TEST(aCardThatNeverStartsStallsPastItsStartAllowance) {
    CardWatchdog watchdog(48000, 5760);
    CHECK(!watchdog.stalled(0, 0) && !watchdog.lastProgress());
    CHECK(!watchdog.stalled(0, 48000));  // a slow start is allowed its second, not the bound
    CHECK(watchdog.stalled(0, 48001));
}

ULTRA_TEST(aSlowStartIsAllowedAndTheBoundRunsFromTheFirstPeriod) {
    CardWatchdog watchdog(48000, 5760);
    CHECK(!watchdog.stalled(0, 20000));
    CHECK(!watchdog.stalled(1, 30000));
    CHECK(!watchdog.stalled(1, 30000 + 5760));
    CHECK(watchdog.stalled(1, 30000 + 5761));
}

}  // namespace ultra::audio
