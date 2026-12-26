// A radio on CAT under the station's other commands: new settings, the operator's stop, and a call
// that waits for the radio first and for the frequency after it.

#include <algorithm>
#include <string>

#include "app/words.hpp"
#include "cat_station.hpp"
#include "check.hpp"
#include "listening_station.hpp"

namespace ultra::app {

namespace {

using Air = ListeningStation::Air;

std::ptrdiff_t count(const EventFeed::Reader& told, EventKind kind) {
    return std::ranges::count(*told, kind, &Event::kind);
}

}  // namespace

// Each opening pulses a port's lines, and may key the radio.
ULTRA_TEST(newSettingsLeaveTheRadiosConnectionOpen) {
    CatStation on;
    CHECK(on.turnOn() && on.rigctld.openings == 1);
    OperatorSettings settings = on.station.settings();
    settings.callsign = "VE2XYZ";
    settings.band = Band::Narrow;
    CHECK(on.station.configure(settings, on.error));
    CHECK(on.station.snapshot().power == Power::On && on.rigctld.openings == 1);
    const std::optional<rig::RadioState>& radio = on.station.snapshot().radio;
    CHECK(radio && radio->connected && radio->frequency_hz == 7'074'000);
    CHECK(!on.rigctld.keyed && on.station.call("W1AW", on.error) && on.runUntilKeyed(true));
    on.station.stopAtOnce();
    CHECK(!on.rigctld.keyed && on.rigctld.openings == 1);
}

ULTRA_TEST(anotherRadioIsReachedAndTheFirstLeft) {
    CatStation on;
    CHECK(on.turnOn());
    const rig::FakeRigctld other;
    CHECK(on.station.configure(keyedBy(other), on.error));
    CHECK(on.station.snapshot().power == Power::Connecting);
    CHECK(within(20.0, [&on] {
        on.station.update();
        return on.station.snapshot().power == Power::On;
    }));
    CHECK(on.rigctld.openings == 1 && other.openings == 1);
    CHECK(on.station.call("W1AW", on.error));
    CHECK(within(20.0, [&on, &other] {
        on.period();
        return other.keyed.load();
    }));
    CHECK(!on.rigctld.keyed);
}

// One port serves one connection: the old one is closed by the time that the new one opens.
ULTRA_TEST(aRadioSetAnotherWayIsLeftBeforeItIsReachedAnew) {
    CatStation on;
    CHECK(on.turnOn());
    OperatorSettings settings = on.station.settings();
    settings.keying_audio = "mic";
    CHECK(on.station.configure(settings, on.error));
    CHECK(within(20.0, [&on] {
        on.station.update();
        return on.station.snapshot().power != Power::Connecting;
    }));
    CHECK(on.station.takeRefusal().empty() && on.station.snapshot().power == Power::On);
    CHECK(on.rigctld.openings == 2);
}

ULTRA_TEST(aStopInMidTransmissionReleasesARadioOnCat) {
    CatStation on;
    CHECK(on.turnOn() && on.station.call("W1AW", on.error) && on.runUntilKeyed(true));
    CHECK(on.station.abort(on.error));
    CHECK(on.runUntilKeyed(false) && on.station.snapshot().power == Power::On);
    CHECK(on.station.answering() == session::Answering::Off && on.rigctld.openings == 1);
    // Idle again, the radio is asked and set.
    CHECK(within(20.0, [&on] {
        on.period();
        return on.station.tuneRadio(7'102'000, "", on.error);
    }));
}

ULTRA_TEST(aStopEndsACallThatStillWaitsForTheRadio) {
    CatStation on;
    const EventFeed::Reader told = on.station.events();
    CHECK(on.turnOn());
    on.rigctld.delay_ms = 100;
    CHECK(on.station.tuneRadio(7'102'000, "", on.error) && on.station.call("W1AW", on.error));
    CHECK(on.station.snapshot().waits_for_radio && on.station.abort(on.error));
    CHECK(on.station.snapshot().call.phase == CallPhase::Idle);
    for (int k = 0; k < 200; ++k)
        CHECK(!on.period());
    CHECK(count(told, EventKind::Calling) == 1 && count(told, EventKind::Ended) == 1);
    CHECK(told->back().end == CallEnd::Aborted);
}

ULTRA_TEST(aStopWhileTheRadioIsReachedTurnsTheStationOff) {
    CatStation on;
    on.rigctld.delay_ms = 100;
    CHECK(on.station.start(on.error) && on.station.abort(on.error));
    CHECK(within(20.0, [&on] {
        on.station.update();
        return on.station.snapshot().power == Power::Off;
    }));
}

ULTRA_TEST(aCallWaitsForTheRadioAndThenForTheFrequency) {
    rig::FakeRigctld rigctld;
    ListeningStation on(keyedBy(rigctld));
    on.air = Air::Carrier;
    CHECK(!on.hear(5.0, [] { return false; }));
    rigctld.delay_ms = 50;
    const StationSnapshot& now = on.station.snapshot();
    CHECK(on.station.call("W1AW", on.error) && now.waits_for_radio);
    CHECK(headlineOf(now).detail == "Waiting for Radio");
    CHECK(!on.station.callAnyway(on.error));
    CHECK(within(5.0, [&on, &now] {
        on.station.update();
        return !now.waits_for_radio;
    }));
    CHECK(on.hear(10.0, [&now] { return now.frequency && now.frequency->waiting_s >= 2.0; }));
    CHECK(headlineOf(now).detail.starts_with("Channel Busy"));
    CHECK(on.station.callAnyway(on.error));
    CHECK(within(5.0, [&on, &now] { return on.hear(0.05, [&now] { return now.transmitting; }); }));
    CHECK(within(5.0, [&rigctld] { return rigctld.keyed.load(); }));
}

// What was heard before says nothing of where the radio now stands.
ULTRA_TEST(aStationListensAnewWhereItsRadioIsTuned) {
    for (const bool by_knob : {true, false}) {
        rig::FakeRigctld rigctld;
        ListeningStation on(keyedBy(rigctld));
        const StationSnapshot& now = on.station.snapshot();
        const auto keys = [&now] { return now.transmitting; };
        const auto placed = [&] {
            return within(5.0, [&] {
                on.station.update();
                return !now.waits_for_radio;
            });
        };
        // Turned, or typed, just before the call: no reading by itself has seen it.
        if (by_knob)
            rigctld.hz = 7'102'000;
        else
            CHECK(within(5.0, [&] {
                on.station.update();
                return on.station.tuneRadio(7'102'000, "", on.error);
            }));
        CHECK(within(5.0, [&] {
            on.station.update();
            return now.radio && !now.radio->busy;
        }));
        CHECK(on.station.call("W1AW", on.error) && placed());
        CHECK(now.radio && now.radio->frequency_hz == 7'102'000);
        CHECK(!on.hear(0.5, keys) && now.frequency && now.frequency->waiting_s);
        CHECK(on.hear(10.0, keys));
    }
}

// The operator hears the frequency busy, turns the knob, and the call goes out where it is free.
ULTRA_TEST(aCallThatWaitsFollowsTheKnob) {
    rig::FakeRigctld rigctld;
    ListeningStation on(keyedBy(rigctld));
    const StationSnapshot& now = on.station.snapshot();
    on.air = Air::Carrier;
    CHECK(!on.hear(5.0, [] { return false; }));
    CHECK(on.station.call("W1AW", on.error));
    CHECK(
        within(5.0, [&] { return on.hear(0.05, [&] { return now.frequency->waiting_s > 1.0; }); }));
    on.air = Air::Quiet;
    rigctld.hz = 7'102'000;
    const auto read = [&] { return now.radio && now.radio->frequency_hz == 7'102'000; };
    CHECK(within(5.0, [&] {
        on.station.update();
        return read();
    }));
    CHECK(!on.hear(2.5, [&now] { return now.transmitting; }));
    // The key-up is near: nothing stands in its way.
    const int reads = rigctld.reads;
    std::this_thread::sleep_for(std::chrono::milliseconds(700));
    CHECK(rigctld.reads == reads && !rigctld.keyed);
    CHECK(on.hear(10.0, [&now] { return now.transmitting; }));
    CHECK(within(5.0, [&rigctld] { return rigctld.keyed.load(); }));
}

ULTRA_TEST(aRadioThatTransmitsEndsTheCallThatWaitsForTheFrequency) {
    rig::FakeRigctld rigctld;
    ListeningStation on(keyedBy(rigctld));
    const EventFeed::Reader told = on.station.events();
    const StationSnapshot& now = on.station.snapshot();
    on.air = Air::Carrier;
    CHECK(!on.hear(5.0, [] { return false; }));
    CHECK(on.station.call("W1AW", on.error));
    CHECK(
        within(5.0, [&] { return on.hear(0.05, [&] { return now.frequency->waiting_s > 1.0; }); }));
    rigctld.stuck = true;
    CHECK(within(
        10.0, [&] { return on.hear(0.05, [&now] { return now.call.phase == CallPhase::Idle; }); }));
    CHECK(on.station.takeRefusal().starts_with("call to W1AW failed: radio may be transmitting"));
    CHECK(count(told, EventKind::Ended) == 1 && told->back().end == CallEnd::NotPlaced);
    CHECK(!told->back().why.empty() && !now.transmitting);
}

// The answer that lets the call go may be the one that says that the radio transmits.
ULTRA_TEST(aCallThatWaitedIsNotPlacedOnARadioThatTransmits) {
    rig::FakeRigctld rigctld;
    ListeningStation on(keyedBy(rigctld));
    const StationSnapshot& now = on.station.snapshot();
    rigctld.stuck = true;
    const int before = rigctld.ptt_reads;
    CHECK(within(20.0, [&] {
        on.station.update();
        return rigctld.ptt_reads > before;
    }));
    CHECK(now.alarm.empty() && on.station.call("W1AW", on.error));
    CHECK(within(10.0, [&] {
        on.station.update();
        return now.call.phase == CallPhase::Idle;
    }));
    CHECK(on.station.takeRefusal().starts_with("call to W1AW failed: radio may be transmitting"));
    CHECK(now.may_transmit && !on.hear(5.0, [&now] { return now.transmitting; }));
}

// A frontend that follows the events hears of it as of any other call.
ULTRA_TEST(aCallFoundReadyTooLateIsGivenUpAllTheSame) {
    CatStation on;
    const EventFeed::Reader told = on.station.events();
    CHECK(on.turnOn());
    on.rigctld.delay_ms = 100;
    CHECK(on.station.tuneRadio(7'102'000, "", on.error) && on.station.call("W1AW", on.error));
    std::this_thread::sleep_for(std::chrono::milliseconds(3'200));
    on.station.update();
    CHECK(on.station.snapshot().call.phase == CallPhase::Idle);
    CHECK(on.station.takeRefusal().starts_with("call to W1AW failed: no response from the radio"));
    CHECK(count(told, EventKind::Calling) == 1 && count(told, EventKind::Ended) == 1);
    CHECK(told->back().end == CallEnd::NotPlaced && !told->back().why.empty());
}

}  // namespace ultra::app
