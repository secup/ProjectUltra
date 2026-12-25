// The radio asked whether it transmits while it is keyed (docs/design/rig.md, The test of the
// keying): what it answers, and that no missing answer keeps its release.

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>

#include "audio/ptt.hpp"
#include "check.hpp"
#include "on_time.hpp"
#include "rig/fake_rigctld.hpp"
#include "rig/opened_radio.hpp"
#include "rig/radio.hpp"

namespace ultra::rig {

namespace {

constexpr std::chrono::milliseconds kWithin{900};
// Where only the answer counts, on a slow computer too.
constexpr std::chrono::milliseconds kUnhurried{10'000};

}  // namespace

ULTRA_TEST(aKeyedRadioTellsWhetherItTransmits) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.radio().transmitsNow(kUnhurried) == false);
    CHECK(net.keying().set(true));
    CHECK(net.radio().transmitsNow(kUnhurried) == true);
    rigctld.muted = true;
    CHECK(net.radio().transmitsNow(kUnhurried) == false);
    CHECK(net.keying().set(false) && !rigctld.keyed && rigctld.openings == 1);
    CHECK(net.radio().state().alarm.empty());
}

// One that another path keys is asked the same.
ULTRA_TEST(aRadioKeyedElsewhereTellsToo) {
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port(), RadioKeying::Elsewhere));
    CHECK(net && net.radio().transmitsNow(kUnhurried) == false);
    rigctld.keyed = true;
    CHECK(net && net.radio().transmitsNow(kUnhurried) == true);
}

ULTRA_ISOLATED_TEST(aHangingAnswerLeavesTheReleaseItsTime) {
    test::OnTime on_time;
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    rigctld.hangs_keyed = true;
    for (const std::chrono::milliseconds within : {kWithin, std::chrono::milliseconds(600)}) {
        CHECK(net.keying().set(true));
        (void)rigctld.takeAsked();
        bool released = false;
        const double ms = msOf([&] {
            CHECK(!net.radio().transmitsNow(within));
            released = net.keying().set(false);
        });
        const auto asked = rigctld.takeAsked();
        CHECK(std::ranges::count(asked, "t", &FakeRigctld::Asked::line) <= 1);
        std::printf("  %d ms given: released after %.0f ms\n", static_cast<int>(within.count()),
                    ms);
        CHECK_ON_TIME(on_time, released && ms < static_cast<double>(within.count()));
        // A slow computer may not get to the release in the turn that connects again.
        CHECK(until([&] { return released || (released = net.keying().set(false)); }));
        CHECK(!rigctld.keyed);
    }
}

// Where the release could not follow in time, or the answer would hardly come, nothing is asked.
ULTRA_ISOLATED_TEST(aRadioTooSlowToAnswerInTimeIsNotAsked) {
    test::OnTime on_time;
    FakeRigctld rigctld;
    const Opened net(rigctldAt(rigctld.port()));
    CHECK(static_cast<bool>(net));
    if (!net) return;
    CHECK(net.keying().set(true));
    const int reads = rigctld.reads;
    CHECK(!net.radio().transmitsNow(std::chrono::milliseconds(300)));
    rigctld.delay_ms = 200;
    // Its answers come within Hamlib's time for one, unless the computer adds as much again.
    CHECK_ON_TIME(on_time, net.keying().set(true));
    CHECK(!net.radio().transmitsNow(kWithin) && rigctld.reads == reads);
    CHECK_ON_TIME(on_time, net.keying().set(false) && rigctld.openings == 1);
    rigctld.delay_ms = 0;
    CHECK(until([&] { return net.keying().set(false); }) && !rigctld.keyed);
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
