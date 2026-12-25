// What the operator sees of a radio on CAT: that it is being reached, that a call waits for it,
// what it says, and what it is set to.

#include <chrono>
#include <string>

#include "cat_station.hpp"
#include "check.hpp"

namespace ultra::app {

ULTRA_TEST(aSlowRadioIsReachedWithoutHoldingUpTheFrontend) {
    CHECK(CatStation().turnOn());  // the first station of a program computes its tables
    CatStation on;
    constexpr int kAnswersAfterMs = 1500;  // far longer than a start computes
    on.rigctld.delay_ms = kAnswersAfterMs;
    const auto asked = std::chrono::steady_clock::now();
    CHECK(on.station.start(on.error));
    const auto took = std::chrono::steady_clock::now() - asked;
    CHECK(took < std::chrono::milliseconds(kAnswersAfterMs));
    CHECK(on.station.snapshot().power == Power::Connecting);
    on.rigctld.delay_ms = 100;
    CHECK(!on.station.call("W1AW", on.error) && !on.station.start(on.error));
    CHECK(!on.station.configure(on.station.settings(), on.error));
    // Chosen meanwhile, and what the station has once it runs.
    CHECK(on.station.setAnswering(session::Answering::Off, on.error));
    CHECK(within(20.0, [&on] {
        on.station.update();
        return on.station.snapshot().power == Power::On;
    }));
    CHECK(on.station.answering() == session::Answering::Off);
    CHECK(on.station.snapshot().radio && on.station.snapshot().radio->frequency_hz == 7'074'000);
    CHECK(on.station.takeRefusal().empty());
}

ULTRA_TEST(aStationStoppedWhileItsRadioIsReachedIsOffAndSaysNothing) {
    CatStation on;
    on.rigctld.delay_ms = 100;
    CHECK(on.station.start(on.error));
    on.station.stopAtOnce();
    CHECK(within(20.0, [&on] {
        on.station.update();
        return on.station.snapshot().power == Power::Off;
    }));
    CHECK(on.station.takeRefusal().empty() && on.rigctld.ptt == 0);
    on.rigctld.delay_ms = 0;
    CHECK(on.turnOn());
}

ULTRA_TEST(aCallWaitsForTheRadiosLastCommand) {
    CatStation on;
    CHECK(on.turnOn());
    on.rigctld.delay_ms = 100;
    CHECK(on.station.tuneRadio(7'102'000, "PKTUSB", on.error));
    CHECK(!on.station.tuneRadio(7'103'000, "", on.error));
    CHECK(on.station.call("W1AW", on.error));
    CHECK(on.station.snapshot().waits_for_radio);
    CHECK(on.station.snapshot().call.phase == CallPhase::Calling);
    CHECK(on.station.snapshot().call.peer == "W1AW");
    CHECK(within(5.0, [&on] {
        on.station.update();
        return !on.station.snapshot().waits_for_radio;
    }));
    CHECK(on.rigctld.hz == 7'102'000 && on.station.takeRefusal().empty());
    CHECK(on.station.snapshot().call.phase == CallPhase::Calling);
    CHECK(!on.station.tuneRadio(7'103'000, "", on.error));
    CHECK(on.runUntilKeyed(true));
}

ULTRA_TEST(aCallThatWaitsCanBeHungUp) {
    CatStation on;
    CHECK(on.turnOn());
    on.rigctld.delay_ms = 100;
    CHECK(on.station.tuneRadio(7'102'000, "", on.error) && on.station.call("W1AW", on.error));
    CHECK(on.station.snapshot().waits_for_radio && on.station.hangUp(on.error));
    CHECK(on.station.snapshot().call.phase == CallPhase::Idle);
    for (int k = 0; k < 200; ++k)
        CHECK(!on.period());
}

ULTRA_TEST(aRadioThatSaysItTransmitsIsShownUntilItDoesNot) {
    CatStation on;
    on.rigctld.stuck = true;
    CHECK(on.turnOn());
    const auto says = [&on] {
        on.station.update();
        return !on.station.snapshot().alarm.empty();
    };
    CHECK(within(20.0, says));
    CHECK(on.station.snapshot().may_transmit && on.station.snapshot().power == Power::On);
    CHECK(!on.station.call("W1AW", on.error));
    on.rigctld.stuck = false;
    CHECK(within(20.0, [&says] { return !says(); }) && !on.station.snapshot().may_transmit);
    // Off, only the operator can say that it ended.
    on.rigctld.stuck = true;
    CHECK(within(20.0, says));
    on.station.stopAtOnce();
    CHECK(on.station.snapshot().power == Power::Off && on.station.snapshot().may_transmit);
    CHECK(!on.station.start(on.error));
    on.station.radioIsReleased();
    CHECK(!on.station.snapshot().may_transmit && on.station.snapshot().alarm.empty());
}

namespace {

// The radio falls silent on the air: its own alarm and its switch say so.
void fallSilentOnTheAir(CatStation& on) {
    CHECK(on.turnOn() && on.station.call("W1AW", on.error) && on.runUntilKeyed(true));
    on.rigctld.silent = true;
    // To the burst's end first: only what the radio does then takes real time.
    for (int k = 0; k < 3000 && on.period(); ++k) {
    }
    CHECK(within(20.0, [&on] {
        on.period();
        return on.station.snapshot().alarm == rig::kReleaseUnconfirmed;
    }));
    CHECK(on.station.snapshot().may_transmit);
    CHECK(!on.station.tuneRadio(7'103'000, "", on.error));
}

}  // namespace

ULTRA_TEST(aReleaseThatWasNotTakenWarnsUntilOneIs) {
    CatStation on;
    fallSilentOnTheAir(on);
    on.rigctld.silent = false;
    CHECK(within(60.0, [&on] {
        on.period();
        return on.station.snapshot().power == Power::Off;
    }));
    CHECK(!on.station.snapshot().may_transmit && on.station.snapshot().alarm.empty());
    CHECK(!on.rigctld.keyed);
}

ULTRA_TEST(aReleaseNeverTakenWarnsUntilTheOperatorSaysSo) {
    CatStation on;
    fallSilentOnTheAir(on);
    on.station.stopAtOnce();
    CHECK(on.station.snapshot().power == Power::Off && on.station.snapshot().may_transmit);
    CHECK(!on.station.start(on.error) && on.station.configure(on.station.settings(), on.error));
    CHECK(on.station.snapshot().may_transmit);
    on.station.radioIsReleased();
    CHECK(!on.station.snapshot().may_transmit && on.station.snapshot().alarm.empty());
}

ULTRA_TEST(aRadioThatFallsSilentIsShownWithItsLastFrequency) {
    CatStation on;
    CHECK(on.turnOn());
    on.rigctld.silent = true;
    CHECK(within(20.0, [&on] {
        on.station.update();
        const auto& radio = on.station.snapshot().radio;
        return radio && !radio->error.empty() && !radio->live;
    }));
    const auto& last = on.station.snapshot().radio;
    CHECK(last && last->frequency_hz == 7'074'000);
    CHECK(!on.station.snapshot().may_transmit && on.station.snapshot().power == Power::On);
}

}  // namespace ultra::app
