// What the operator does with the queue and the log: nothing deleted is ever sent, and the rest
// goes in its order.

#include <algorithm>
#include <array>
#include <cstdint>
#include <span>
#include <string>
#include <vector>

#include "app/station_controller.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

using Ids = std::vector<std::uint64_t>;
using Texts = std::vector<std::string>;

std::uint64_t queueText(StationController& station, const std::string& to,
                        const std::string& text) {
    std::string error;
    CHECK(station.sendText(to, text, error));
    return station.log().entries().back().id;
}

bool removed(StationController& station, const Ids& ids) {
    std::string error;
    const bool done = station.remove(ids, error);
    CHECK(done == error.empty());
    return done;
}

// Everything the station received, in order.
Texts receivedBy(const StationController& station) {
    Texts texts;
    for (const LogEntry& entry : station.log().entries())
        if (entry.direction == Direction::Received)
            texts.emplace_back(entry.bytes.begin(), entry.bytes.end());
    return texts;
}

// Long enough for the stations' cores to carry out what they were told.
void settle(SimulatedStations& on) {
    CHECK(!on.runUntil(0.05, [] { return false; }));
}

void callThrough(SimulatedStations& on, StationController& from, const std::string& to) {
    std::string error;
    CHECK(from.call(to, error));
    CHECK(on.runUntilIdle(400.0));
}

}  // namespace

// The core holds what a call handed it and never sent: deleting must reach it there.
ULTRA_TEST(whatIsDeletedAfterAnUnansweredCallIsNeverSent) {
    SimulatedStations on;
    std::string error;
    on.b.stopAtOnce();
    queueText(on.a, "W1AW", "one");
    const std::uint64_t two = queueText(on.a, "W1AW", "two");
    queueText(on.a, "W1AW", "three");
    callThrough(on, on.a, "W1AW");
    CHECK(removed(on.a, {two}));
    settle(on);
    CHECK(on.a.log().find(two) == nullptr);
    queueText(on.a, "W1AW", "four");
    CHECK(on.b.start(error));
    callThrough(on, on.a, "W1AW");
    CHECK(receivedBy(on.b) == Texts({"one", "three", "four"}));
    for (const LogEntry& entry : on.a.log().entries())
        CHECK(entry.progress == Progress::Delivered);
}

// Both dial at once: the one that ends up answering keeps its queue, and may delete from it with
// that call still up.
ULTRA_TEST(whatIsDeletedAfterACrossedCallIsNeverSent) {
    SimulatedStations on;
    std::string error;
    const Ids a_ids{queueText(on.a, "W1AW", "a one"), queueText(on.a, "W1AW", "a two")};
    const Ids b_ids{queueText(on.b, "VE2ABC", "b one"), queueText(on.b, "VE2ABC", "b two")};
    CHECK(on.a.call("W1AW", error) && on.b.call("VE2ABC", error));
    CHECK(!removed(on.a, {a_ids[0]}) && !removed(on.b, {b_ids[0]}));
    const auto received = [](const StationController& s) { return !receivedBy(s).empty(); };
    CHECK(on.runUntil(400.0, [&] { return received(on.a) || received(on.b); }));
    const bool a_answered = received(on.a);
    StationController& answerer = a_answered ? on.a : on.b;
    const StationController& caller = a_answered ? on.b : on.a;
    CHECK(answerer.snapshot().call.phase == CallPhase::Connected);
    CHECK(removed(answerer, {(a_answered ? a_ids : b_ids)[0]}));
    CHECK(on.runUntilIdle(400.0));
    CHECK(receivedBy(caller).empty());
    callThrough(on, answerer, a_answered ? "W1AW" : "VE2ABC");
    CHECK(receivedBy(caller) == Texts{a_answered ? "a two" : "b two"});
}

ULTRA_TEST(whatACallCarriesIsRefusedUntilItIsHungUp) {
    SimulatedStations on;
    std::string error;
    const std::uint64_t carried = queueText(on.a, "W1AW", "carried");
    CHECK(on.a.call("W1AW", error));
    const std::uint64_t later = queueText(on.a, "W1AW", "later");
    CHECK(!on.a.remove(Ids{carried}, error) && error.ends_with("hang up first"));
    CHECK(!removed(on.a, {later, carried}) && on.a.log().entries().size() == 2);
    CHECK(on.runUntil(100.0,
                      [&] { return on.a.log().entry(carried).progress == Progress::Sending; }));
    CHECK(!removed(on.a, {carried}));
    CHECK(removed(on.a, {later}));
    CHECK(on.a.hangUp(error) && on.runUntilIdle(300.0));
    CHECK(removed(on.a, {carried}) && on.a.log().entries().empty());
    // Hung up before the core began: nothing carries it any more.
    const std::uint64_t given_up = queueText(on.a, "W1AW", "given up");
    CHECK(on.a.call("W1AW", error) && on.a.hangUp(error) && removed(on.a, {given_up}));
    queueText(on.a, "W1AW", "instead");
    callThrough(on, on.a, "W1AW");
    CHECK(receivedBy(on.b).back() == "instead");
    for (const std::string& text : receivedBy(on.b))
        CHECK(text != "later" && text != "given up");
}

// A dial given up before the core's first step ends itself, not the one made after it.
ULTRA_TEST(anEarlierDialsEndIsNotTheNextOnes) {
    SimulatedStations on;
    std::string error;
    const std::uint64_t given_up = queueText(on.a, "W1AW", "given up");
    CHECK(on.a.call("W1AW", error) && on.a.hangUp(error) && removed(on.a, {given_up}));
    const std::uint64_t instead = queueText(on.a, "W1AW", "instead");
    CHECK(on.a.call("W1AW", error));
    // One period of the card is one control step: it carries out all five commands.
    on.air.run(480);
    on.a.update();
    CHECK(on.a.snapshot().call.phase == CallPhase::Calling);
    CHECK(!on.a.remove(Ids{instead}, error) && error.ends_with("hang up first"));
    CHECK(on.runUntilIdle(400.0));
    CHECK(receivedBy(on.b) == Texts{"instead"});
    CHECK(on.a.log().entries().size() == 1);
    CHECK(std::ranges::count(on.a.log().entries(), Progress::Delivered, &LogEntry::progress) == 1);
}

ULTRA_TEST(deletingAllThatIsQueuedKeepsWhatACallCarries) {
    SimulatedStations on;
    std::string error;
    CHECK(!on.a.removeQueued({}, error) && error == "nothing is queued");
    queueText(on.a, "K1ABC", "elsewhere");
    queueText(on.a, "W1AW", "carried");
    CHECK(on.a.call("W1AW", error));
    CHECK(!on.a.removeQueued("W1AW", error) && error.ends_with("hang up first"));
    queueText(on.a, "W1AW", "later");
    queueText(on.a, "N1XYZ", "third station");
    CHECK(on.a.removeQueued("n1xyz", error) && on.a.log().queued("N1XYZ").empty());
    CHECK(on.a.log().queued().size() == 3 && !on.a.removeQueued("not a call", error));
    CHECK(on.a.removeQueued({}, error));
    CHECK(on.a.notices().back().starts_with("2 queued deleted, 1 kept"));
    settle(on);
    CHECK(on.a.log().entries().size() == 1);
    CHECK(on.runUntilIdle(400.0));
    callThrough(on, on.a, "W1AW");
    CHECK(receivedBy(on.b) == Texts{"carried"});
}

// More stations' queues in the core than its commands have room for: nothing goes, and a later try
// takes all.
ULTRA_TEST(aFullCommandQueueRemovesNothing) {
    SimulatedComputer computer(1);
    StationController station(operatorOf("VE2ABC"), computer.machine());
    std::string error;
    CHECK(station.start(error));
    const std::uint64_t held = queueText(station, "W1AW", "held");
    CHECK(station.call("W1AW", error) && station.hangUp(error));
    int given = 0;  // no period runs, so nothing takes them
    while (station.setAnswering(session::Answering::Automatic, error) && given < 1000)
        ++given;
    CHECK(given < 1000);
    CHECK(!removed(station, {held}) && station.log().find(held) != nullptr);
    std::vector<float> played(480);
    const std::vector<float> quiet(480);
    computer.period(quiet, played);
    station.update();
    CHECK(removed(station, {held}));
    computer.period(quiet, played);
    station.update();
    CHECK(station.log().entries().empty());
}

ULTRA_TEST(nothingIsQueuedForTheStationItself) {
    SimulatedStations on;
    std::string error;
    for (const char* own : {"VE2ABC", "ve2abc"}) {
        CHECK(!on.a.sendText(own, "hello me", error));
        CHECK(error == "that is this station's own callsign");
        CHECK(!on.a.sendFile(own, "log.txt", {1, 2, 3}, error));
        CHECK(!on.a.call(own, error) && error == "that is this station's own callsign");
    }
    CHECK(on.a.log().entries().empty());
}

// The operator takes another callsign, for which something was queued first of all.
ULTRA_TEST(whatIsNowForTheStationItselfFailsAndLetsTheRestGo) {
    SimulatedStations on;
    std::string error;
    on.a.stopAtOnce();
    const std::uint64_t own = queueText(on.a, "N1XYZ", "for the one I become");
    const std::uint64_t other = queueText(on.a, "W1AW", "for another");
    OperatorSettings settings = on.a.settings();
    settings.callsign = "N1XYZ";
    CHECK(on.a.configure(settings, error) && on.a.start(error));
    const LogEntry& refused = on.a.log().entry(own);
    CHECK(refused.progress == Progress::Failed);
    CHECK(refused.why == "that is this station's own callsign");
    CHECK(on.a.notices().back().starts_with("not sent to N1XYZ"));
    callThrough(on, on.a, "W1AW");
    CHECK(on.a.log().entry(other).progress == Progress::Delivered);
    CHECK(receivedBy(on.b) == Texts{"for another"});
    CHECK(!on.a.sendAgain(own, error) && error == "that is this station's own callsign");
    CHECK(removed(on.a, {own}) && on.a.log().find(own) == nullptr);
}

ULTRA_TEST(whatWasSentIsSentAgainAsANewEntry) {
    SimulatedStations on;
    std::string error;
    const std::uint64_t sent = queueText(on.a, "W1AW", "hello");
    CHECK(!on.a.sendAgain(sent, error));  // it waits still
    callThrough(on, on.a, "W1AW");
    CHECK(on.a.sendAgain(sent, error));
    const LogEntry& again = on.a.log().entries().back();
    CHECK(again.id != sent && again.progress == Progress::Queued && again.peer == "W1AW");
    CHECK(on.a.log().entry(sent).progress == Progress::Delivered);
    // The finished one goes; its copy does not.
    CHECK(removed(on.a, on.a.log().finished()) && on.a.log().entries().size() == 1);
    callThrough(on, on.a, "W1AW");
    CHECK(receivedBy(on.b) == Texts({"hello", "hello"}));
    CHECK(!on.b.sendAgain(on.b.log().entries().front().id, error));  // received
    CHECK(removed(on.b, on.b.log().finished()) && on.b.log().entries().empty());
    CHECK(!on.b.sendAgain(0, error));  // gone
}

}  // namespace ultra::app
