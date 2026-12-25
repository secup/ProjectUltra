// The radio on CAT of an operator who only listens: read, and never sent a keying command.

#include <optional>
#include <string>

#include "app/monitoring.hpp"
#include "cat_station.hpp"
#include "check.hpp"

namespace ultra::app {

namespace {

// A station on CAT, and the monitor that may take its place.
struct Listening : CatStation {
    Monitoring monitoring{station, computer.machine(), {}};

    // Looks as a frontend does until `done`; the radio keeps real time, and the card runs.
    template <typename Done>
    bool look(Done done) {
        return within(20.0, [&] {
            (void)period();
            monitoring.update();
            return done();
        });
    }
    rig::RadioState radio() const { return monitoring.radio().value_or(rig::RadioState{}); }
    bool standsAt(std::int64_t hz) {
        return look([&] {
            const rig::RadioState now = radio();
            return now.live && now.frequency_hz == hz;
        });
    }
};

}  // namespace

ULTRA_TEST(theMonitorReadsTheRadioAndNeverKeysIt) {
    Listening on;
    CHECK(!on.monitoring.radio());
    CHECK(on.monitoring.start(on.error));
    CHECK(on.standsAt(7'074'000) && on.radio().mode == "USB");
    on.rigctld.hz = 7'102'000;  // the operator's knob
    CHECK(on.standsAt(7'102'000));
    // Nothing of the station's reaches the radio meanwhile.
    CHECK(!on.station.testRadio(on.settingsOf(), on.error) && on.error == kOnlyListens);
    CHECK(!on.station.tuneRadio(14'105'000, "", on.error) && !on.station.start(on.error));
    on.rigctld.silent = true;
    CHECK(on.look([&] { return !on.radio().error.empty(); }));
    CHECK(on.monitoring.on());
    on.rigctld.silent = false;
    CHECK(on.standsAt(7'102'000));
    CHECK(on.monitoring.stop(on.error) && !on.monitoring.radio());
    CHECK(on.rigctld.key_commands == 0 && on.rigctld.hz == 7'102'000);
}

ULTRA_TEST(theStationHasItsRadioBackAfterTheMonitor) {
    Listening on;
    CHECK(on.turnOn());
    CHECK(on.monitoring.start(on.error));
    const int keyed = on.rigctld.key_commands;
    CHECK(on.standsAt(7'074'000));
    CHECK(on.rigctld.key_commands == keyed);
    CHECK(on.monitoring.stop(on.error));
    CHECK(on.look([&] { return on.station.snapshot().power == Power::On; }));
    CHECK(on.station.snapshot().radio.value_or(rig::RadioState{}).frequency_hz == 7'074'000);

    CHECK(on.station.call("W1AW", on.error) && on.runUntilKeyed(true));
}

// A radio that is off, or not all set yet, keeps nobody from listening.
ULTRA_TEST(aListenerNeedsNoRadio) {
    Listening on;
    on.rigctld.silent = true;
    CHECK(on.monitoring.start(on.error));
    CHECK(on.look([&] { return !on.radio().error.empty(); }));
    CHECK(on.monitoring.on() && !on.radio().frequency_hz);
    on.rigctld.silent = false;  // switched on
    CHECK(on.standsAt(7'074'000));
}

ULTRA_TEST(noMonitorStartsWhileTheRadioIsTested) {
    Listening on;
    CHECK(on.station.testRadio(on.settingsOf(), on.error));
    CHECK(!on.monitoring.start(on.error) && on.error == kBeingTested);
    CHECK(on.look([&] { return on.station.snapshot().power == Power::Off; }));
    CHECK(on.monitoring.start(on.error));
}

}  // namespace ultra::app
