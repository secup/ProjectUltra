// Calls the operator is asked about: accepted, refused, given up, and a station that asks nobody.

#include <algorithm>
#include <string>
#include <vector>

#include "app/callers.hpp"
#include "app/station_controller.hpp"
#include "app/words.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

// B asks its operator; A has a message for it and calls.
struct Asked {
    SimulatedStations on;
    std::string error;

    Asked() {
        CHECK(on.b.setAnswering(session::Answering::Ask, error));
        CHECK(on.a.sendText("W1AW", "hello", error) && on.a.call("W1AW", error));
        CHECK(on.runUntil(60.0, [this] { return !on.b.callers().empty(); }));
    }
    bool told(const std::string& notice) const {
        return std::ranges::count(on.b.notices(), notice) == 1;
    }
};

}  // namespace

ULTRA_TEST(aCallerIsShownAndAnsweredOnceAccepted) {
    Asked asked;
    SimulatedStations& on = asked.on;
    const Caller caller = on.b.callers().front();
    CHECK(caller.name == "VE2ABC" && caller.snr_db && caller.band == Band::Wide);
    CHECK_NEAR(caller.snr_db.value_or(0.0), 20.0, 3.0);
    CHECK(caller.seconds_left > 1.0 && !caller.accepted && asked.told("VE2ABC is calling"));
    CHECK(!on.runUntil(2.0, [] { return false; }));
    CHECK(on.b.callers().front().seconds_left < caller.seconds_left);
    CHECK(on.b.log().entries().empty());
    CHECK(on.b.acceptCall("VE2ABC", asked.error) && on.b.callers().front().accepted);
    CHECK(on.runUntil(120.0, [&on] { return !on.b.log().entries().empty(); }));
    CHECK(on.b.callers().empty() && on.b.log().entries().front().peer == "VE2ABC");
    CHECK(on.runUntilIdle(300.0));
    CHECK(on.a.log().entries().front().progress == Progress::Delivered);
}

// From its answer until the call is up the other station has no call to show, and can take the
// answer back.
ULTRA_TEST(anAnswerCanBeTakenBack) {
    SimulatedStations on;
    std::string error;
    const EventFeed::Reader told = on.b.events();
    CHECK(on.a.sendText("W1AW", "hello", error) && on.a.call("W1AW", error));
    CHECK(on.runUntil(60.0, [&on] { return on.b.snapshot().call.answers; }));
    CHECK(on.b.snapshot().call.phase == CallPhase::Idle);
    CHECK(headlineOf(on.b.snapshot(), on.b.answering()).state != StationState::Listening);
    CHECK(on.b.hangUp(error) && on.b.setAnswering(session::Answering::Off, error));
    CHECK(!on.runUntil(5.0, [] { return false; }) && !on.b.snapshot().call.answers);
    CHECK(on.runUntil(400.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(on.b.log().entries().empty() && on.a.log().queued().size() == 1);
    CHECK(std::ranges::count(*told, EventKind::Connected, &Event::kind) == 0);
    CHECK(std::ranges::count(*told, EventKind::Ended, &Event::kind) == 0);
}

ULTRA_TEST(aRefusedCallerIsNotAnsweredNorShownAgain) {
    Asked asked;
    SimulatedStations& on = asked.on;
    CHECK(on.b.refuseCall("VE2ABC", asked.error) && on.b.callers().empty());
    CHECK(!on.b.acceptCall("VE2ABC", asked.error) && !asked.error.empty());
    CHECK(on.runUntil(400.0, [&on] {
        CHECK(on.b.callers().empty());
        return on.a.snapshot().call.phase == CallPhase::Idle;
    }));
    CHECK(on.b.log().entries().empty() && on.a.log().queued().size() == 1);
}

ULTRA_TEST(aCallerThatGivesUpIsNoLongerShown) {
    Asked asked;
    SimulatedStations& on = asked.on;
    CHECK(on.a.hangUp(asked.error));
    CHECK(on.runUntil(200.0, [&on] { return on.b.callers().empty(); }));
    CHECK(asked.told("VE2ABC stopped calling"));
    CHECK(on.b.snapshot().power == Power::On);
}

ULTRA_TEST(aStationTurnedOffHasNobodyWaiting) {
    Asked asked;
    asked.on.b.stopAtOnce();
    CHECK(asked.on.b.callers().empty() && !asked.on.b.acceptCall("VE2ABC", asked.error));
}

// Its next call has another seq: the operator's word was for the one that ended.
ULTRA_TEST(anAcceptHoldsForItsOwnCallAlone) {
    EventFeed feed;
    Callers callers(feed);
    engine::StationEvent event{};
    event.kind = engine::StationEventKind::IncomingCall;
    event.seq = 5;
    event.incoming =
        session::IncomingCall{.caller = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{}),
                              .band = Band::Narrow,
                              .channel_snr_db = 3.0,
                              .next_call_at = samplesFromSeconds(12.5)};
    CHECK(callers.take(event) == "VE2ABC is calling");
    callers.accept("VE2ABC");
    callers.look(samplesFromSeconds(2.0));
    CHECK(callers.waiting().front().seconds_left == 10.0);
    CHECK(callerText(callers.waiting().front()) ==
          "SNR 3 dB, 500 Hz. Accepted: answered when it calls again");
    CHECK(callers.take(event).empty() && callers.waiting().front().accepted);
    event.seq = 6;
    CHECK(callers.take(event).empty() && !callers.waiting().front().accepted);
    callers.look(samplesFromSeconds(2.0));
    CHECK(callerText(callers.waiting().front()) ==
          "SNR 3 dB, 500 Hz. At least 10 s left to accept");
    callers.look(samplesFromSeconds(20.0));
    CHECK(callerText(callers.waiting().front()) ==
          "SNR 3 dB, 500 Hz. It may call again at any moment");
    event.kind = engine::StationEventKind::IncomingGone;
    event.seq = 5;
    CHECK(callers.take(event).empty() && callers.waiting().size() == 1);
    event.seq = 6;
    CHECK(callers.take(event) == "VE2ABC stopped calling" && callers.waiting().empty());
}

}  // namespace ultra::app
