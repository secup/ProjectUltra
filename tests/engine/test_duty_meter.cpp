// The duty meter alone (engine.md, Duty): the fraction of the window a transmitter's audio was on
// the air, a key-down counted in part at either edge of the window, and old key-downs forgotten.

#include <limits>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "engine/duty_meter.hpp"

namespace ultra::engine {

ULTRA_TEST(anIdleTransmitterReadsZero) {
    const DutyMeter meter(1000);
    CHECK(meter.duty(0) == 0.0 && meter.duty(5000) == 0.0);
}

// 300 of the last 1000 samples on the air, in two key-downs.
ULTRA_TEST(theDutyIsTheKeyedShareOfTheWindow) {
    DutyMeter meter(1000);
    meter.keyed(100, 300);
    meter.keyed(500, 600);
    CHECK(meter.duty(1000) == 0.3);
}

// The window [500, 1500) holds the second half of the first key-down and the first half of the
// second: a key-down straddling either edge counts only inside it.
ULTRA_TEST(aKeyDownCountsOnlyInsideTheWindow) {
    DutyMeter meter(1000);
    meter.keyed(0, 1000);
    meter.keyed(1400, 1600);
    CHECK(meter.duty(1500) == 0.6);
    CHECK(meter.duty(3000) == 0.0);
}

// A key-down that ended a window before a later one started reaches no later reading; the meter
// forgets it and still reads the rest exactly.
ULTRA_TEST(oldKeyDownsAreForgotten) {
    DutyMeter meter(1000);
    for (SampleTime start = 0; start < 100'000; start += 1000)
        meter.keyed(start, start + 500);
    CHECK(meter.duty(100'000) == 0.5);
}

// The key-down still on the air counts up to `now`; once it is reported, the same span from
// Playout is not counted again.
ULTRA_TEST(thePlayingKeyDownCountsOnce) {
    DutyMeter meter(1000);
    meter.keyed(0, 200);
    const DutyMeter::Span playing{.start = 500, .end = std::numeric_limits<SampleTime>::max()};
    CHECK(meter.duty(1000, playing) == 0.7);
    meter.keyed(500, 1100);
    CHECK(meter.duty(1100, DutyMeter::Span{.start = 500, .end = 1100}) == 0.7);
}

// A key-down of no length is no key-down.
ULTRA_TEST(anEmptyKeyDownAddsNothing) {
    DutyMeter meter(1000);
    meter.keyed(200, 200);
    CHECK(meter.duty(1000) == 0.0);
}

}  // namespace ultra::engine
