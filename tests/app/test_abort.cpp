// The operator's stop: it always ends the transmission, keeps the station where it can, and says
// what is left to decide.

#include <algorithm>
#include <span>
#include <string>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/station_controller.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

// A calls B with a file, and has sent part of it.
struct MidFile {
    SimulatedStations on;
    std::string error;

    MidFile() {
        CHECK(on.a.sendFile("W1AW", "long.bin", incompressible(20'000), error));
        CHECK(on.a.call("W1AW", error));
        CHECK(on.runUntil(100.0, [this] {
            return on.a.snapshot().call.phase == CallPhase::Connected &&
                   on.a.snapshot().transmitting;
        }));
    }
};

bool silentPeriod(SimulatedComputer& computer) {
    const std::vector<float> quiet(480, 0.0F);
    std::vector<float> played(480, 1.0F);
    computer.period(quiet, played);
    return std::ranges::all_of(played, [](float sample) { return sample == 0.0F; });
}

}  // namespace

ULTRA_TEST(aStopInMidFileKeepsTheStationAndAnswersNobody) {
    MidFile mid;
    SimulatedStations& on = mid.on;
    CHECK(on.a.abort(mid.error));
    CHECK(on.a.answering() == session::Answering::Off);
    CHECK(silentPeriod(on.a_computer));
    CHECK(on.runUntil(5.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(on.a.snapshot().power == Power::On && !on.a.snapshot().transmitting);
    CHECK(on.a.log().entries().front().progress == Progress::Failed);
    // Running, and as the operator left it: two things.
    CHECK(on.a.answering() == session::Answering::Off);
    CHECK(on.a.settings().answering == session::Answering::Automatic);
    CHECK(on.runUntil(300.0, [&on] { return on.b.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(on.b.call("VE2ABC", mid.error));
    CHECK(!on.runUntil(60.0, [&on] { return on.a.snapshot().transmitting; }));
    CHECK(on.a.setAnswering(on.a.settings().answering, mid.error));
    CHECK(on.runUntil(200.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Connected; }));
    CHECK(on.a.answering() == session::Answering::Automatic);
}

ULTRA_TEST(theIdOwedAfterAStopGoesOnTheOperatorsWord) {
    MidFile mid;
    SimulatedStations& on = mid.on;
    CHECK(on.a.abort(mid.error));
    CHECK(on.runUntil(5.0, [&on] { return on.a.snapshot().ident_owed; }));
    CHECK(!on.runUntil(60.0, [&on] { return on.a.snapshot().transmitting; }));
    // Other settings would forget it.
    CHECK(!on.a.configure(on.a.settings(), mid.error));
    CHECK(mid.error ==
          "the station ID is not sent yet: send it, or turn the station off, before changing the "
          "station's settings");
    CHECK(on.a.sendOwedIdent(mid.error));
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().transmitting; }));
    CHECK(on.runUntil(60.0, [&on] { return !on.a.snapshot().ident_owed; }));
}

// Asked for in the same breath as the stop, before the state says that it is owed.
ULTRA_TEST(anIdAskedForAtOnceIsSettledBehindTheCallsEnd) {
    MidFile mid;
    SimulatedStations& on = mid.on;
    const EventFeed::Reader told = on.a.events();
    CHECK(on.a.abort(mid.error) && on.a.sendOwedIdent(mid.error));
    const auto count = [&told](EventKind kind) {
        return std::ranges::count(*told, kind, &Event::kind);
    };
    const auto place = [&told](EventKind kind) {
        return std::ranges::find(*told, kind, &Event::kind) - told->begin();
    };
    CHECK(on.runUntil(60.0, [&count] { return count(EventKind::IdentSettled) == 1; }));
    CHECK(!on.a.snapshot().ident_owed && place(EventKind::Ended) < place(EventKind::Keyed));
    CHECK(place(EventKind::Keyed) < place(EventKind::IdentSettled) && !told->back().ident_owed);
    // Nothing owed is an answer too, and a word given twice has one.
    told->clear();
    CHECK(on.a.sendOwedIdent(mid.error));
    CHECK(!on.runUntil(5.0, [] { return false; }));
    CHECK(count(EventKind::IdentSettled) == 1 && !told->back().ident_owed);
    CHECK(count(EventKind::Keyed) == 0);
}

// An operator who will not transmit any more: off is the way out, and nothing is sent on it.
ULTRA_TEST(aStationThatOwesItsIdTurnsOffWithoutSendingIt) {
    for (const bool asked : {false, true}) {
        MidFile mid;
        SimulatedStations& on = mid.on;
        CHECK(on.a.abort(mid.error));
        CHECK(on.runUntil(5.0, [&on] { return on.a.snapshot().ident_owed; }));
        if (asked) CHECK(on.a.sendOwedIdent(mid.error));
        const EventFeed::Reader told = on.a.events();
        on.a.stop();
        CHECK(on.runUntil(2.0, [&on] { return on.a.snapshot().power == Power::Off; }));
        CHECK(std::ranges::count(*told, EventKind::Keyed, &Event::kind) == 0);
        CHECK(!on.a.snapshot().ident_owed);
        OperatorSettings narrow = on.a.settings();
        narrow.band = Band::Narrow;
        CHECK(on.a.configure(narrow, mid.error) && on.a.start(mid.error));
        CHECK(!on.a.snapshot().ident_owed);
    }
}

// The core takes no more commands: the stop does not wait for one.
ULTRA_TEST(aStopThatIsNotTakenTurnsTheStationOff) {
    MidFile mid;
    StationController& station = mid.on.a;
    while (station.setAnswering(session::Answering::Automatic, mid.error)) {
    }
    CHECK(station.abort(mid.error));
    CHECK(station.snapshot().power == Power::Off && !station.snapshot().transmitting);
    CHECK(silentPeriod(mid.on.a_computer));
    CHECK(!station.abort(mid.error) && mid.error == "the station is off");
}

ULTRA_TEST(aStopWhileTheStationIsStoppingEndsThatAtOnce) {
    MidFile mid;
    gui::Desk desk(mid.on.a, {});
    desk.turnOff();
    CHECK(mid.on.a.snapshot().power == Power::Stopping && mid.on.a.snapshot().transmitting);
    desk.abort();
    CHECK(mid.on.a.snapshot().power == Power::Off && desk.refusal().empty());
}

ULTRA_TEST(anIdleStationRestartsOnNewSettingsAndAnswersAsItDid) {
    SimulatedStations on;
    std::string error;
    CHECK(on.a.setAnswering(session::Answering::Ask, error));
    CHECK(!on.runUntil(1.0, [] { return false; }));
    OperatorSettings renamed = on.a.settings();
    renamed.callsign = "VE2XYZ";
    CHECK(on.a.configure(renamed, error) && on.a.snapshot().power == Power::On);
    CHECK(on.a.answering() == session::Answering::Ask);
    CHECK(on.b.call("VE2XYZ", error));
    CHECK(on.runUntil(60.0, [&on] { return !on.a.callers().empty(); }));
    CHECK(on.b.hangUp(error));
    CHECK(on.runUntil(300.0, [&on] { return on.a.callers().empty(); }));
    // Stopped by its operator, it stays silent under new settings too.
    CHECK(on.a.abort(error) && !on.runUntil(1.0, [] { return false; }));
    renamed.callsign = "VE2ABC";
    CHECK(on.a.configure(renamed, error) && on.a.answering() == session::Answering::Off);
    CHECK(!on.runUntil(1.0, [] { return false; }));
    CHECK(on.a.answering() == session::Answering::Off);
    CHECK(on.a.settings().answering == session::Answering::Ask);
}

// A host that stops listening in mid-call, on either side.
ULTRA_TEST(answeringNoMoreLeavesTheCallAlone) {
    SimulatedStations on;
    std::string error;
    const EventFeed::Reader told = on.b.events();
    CHECK(on.a.sendFile("W1AW", "file.bin", incompressible(20'000), error));
    CHECK(on.a.call("W1AW", error));
    CHECK(on.runUntil(100.0, [&on] {
        return on.a.snapshot().call.phase == CallPhase::Connected &&
               on.b.snapshot().call.phase == CallPhase::Connected;
    }));
    CHECK(on.a.setAnswering(session::Answering::Off, error));
    CHECK(on.b.setAnswering(session::Answering::Off, error));
    CHECK(on.runUntil(300.0, [&on] { return !on.b.log().entries().empty(); }));
    CHECK(on.b.answering() == session::Answering::Off && on.runUntilIdle(300.0));
    CHECK(on.a.log().entries().front().progress == Progress::Delivered);
    CHECK(std::ranges::count(*told, EventKind::Ended, &Event::kind) == 1);
}

ULTRA_TEST(aCallUnderWayKeepsItsSettings) {
    MidFile mid;
    OperatorSettings narrow = mid.on.a.settings();
    narrow.band = Band::Narrow;
    CHECK(!mid.on.a.configure(narrow, mid.error));
    CHECK(mid.error == "end the call before changing the station's settings");
    CHECK(mid.on.a.settings().band == Band::Wide && mid.on.a.snapshot().transmitting);
}

}  // namespace ultra::app
