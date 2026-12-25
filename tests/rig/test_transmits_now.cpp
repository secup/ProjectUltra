// The radio asked whether it transmits while it is keyed (docs/design/rig.md, The test of the
// keying): what it answers, and that no missing answer keeps its release.

#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>

#include "audio/ptt.hpp"
#include "check.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
#include "rig/radio.hpp"

namespace ultra::rig {

namespace {

constexpr std::chrono::milliseconds kWithin{900};

}  // namespace

ULTRA_TEST(aKeyedRadioTellsWhetherItTransmits) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().transmitsNow(kWithin) == false);
    CHECK(net.keying().set(true));
    CHECK(net.radio().transmitsNow(kWithin) == true);
    rigctld.muted = true;
    CHECK(net.radio().transmitsNow(kWithin) == false);
    CHECK(net.keying().set(false) && !rigctld.keyed && rigctld.openings == 1);
    CHECK(net.radio().state().alarm.empty());
}

// One that another path keys is asked the same.
ULTRA_TEST(aRadioKeyedElsewhereTellsToo) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port(), RadioKeying::Elsewhere));
    CHECK(net && net.radio().transmitsNow(kWithin) == false);
    rigctld.keyed = true;
    CHECK(net && net.radio().transmitsNow(kWithin) == true);
}

ULTRA_ISOLATED_TEST(aHangingAnswerLeavesTheReleaseItsTime) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.hangs_keyed = true;
    for (const std::chrono::milliseconds within : {kWithin, std::chrono::milliseconds(600)}) {
        CHECK(net.keying().set(true));
        const double ms = msOf([&] {
            CHECK(!net.radio().transmitsNow(within));
            CHECK(net.keying().set(false));
        });
        std::printf("  %d ms given: released after %.0f ms\n", static_cast<int>(within.count()),
                    ms);
        CHECK(!rigctld.keyed && ms < static_cast<double>(within.count()));
    }
}

// Where the release could not follow in time, or the answer would hardly come, nothing is asked.
ULTRA_ISOLATED_TEST(aRadioTooSlowToAnswerInTimeIsNotAsked) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.keying().set(true));
    const int reads = rigctld.reads;
    CHECK(!net.radio().transmitsNow(std::chrono::milliseconds(300)));
    rigctld.delay_ms = 250;
    CHECK(net.keying().set(true));
    CHECK(!net.radio().transmitsNow(kWithin) && rigctld.reads == reads);
    CHECK(net.keying().set(false) && !rigctld.keyed && rigctld.openings == 1);
}

ULTRA_TEST(aClosedLineLeavesNothingToAsk) {
    const FakeRigctld rigctld;
    Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    net.opened.keying.reset();
    CHECK(!net.radio().transmitsNow(kWithin));
}

}  // namespace ultra::rig
