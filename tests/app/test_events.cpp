// The controller's one stream of events: each once, in its place, and one end for every call.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "app/event_feed.hpp"
#include "app/station_controller.hpp"
#include "check.hpp"
#include "simulated_stations.hpp"

namespace ultra::app {

namespace {

using Events = std::vector<Event>;

Events drain(const EventFeed::Reader& reader) {
    Events events(reader->begin(), reader->end());
    reader->clear();
    return events;
}

std::ptrdiff_t count(const Events& events, EventKind kind) {
    return std::ranges::count(events, kind, &Event::kind);
}

const Event& only(const Events& events, EventKind kind) {
    CHECK(count(events, kind) == 1);
    return *std::ranges::find(events, kind, &Event::kind);
}

// Where the first event of `kind` stands; past the end when there is none.
std::ptrdiff_t place(const Events& events, EventKind kind) {
    return std::distance(events.begin(), std::ranges::find(events, kind, &Event::kind));
}

// Keyed and unkeyed in turn, and one end for every call begun, after it.
void checkWhole(const Events& events) {
    bool keyed = false;
    std::vector<std::uint32_t> open;
    std::vector<std::uint32_t> ended;
    for (const Event& event : events) {
        if (event.kind == EventKind::Keyed || event.kind == EventKind::Unkeyed) {
            CHECK(keyed != (event.kind == EventKind::Keyed));
            keyed = !keyed;
        }
        const bool begins = event.kind == EventKind::Calling ||
                            (event.kind == EventKind::Connected && !event.placed);
        if (begins) {
            CHECK(event.call != 0 && std::ranges::count(open, event.call) == 0);
            open.push_back(event.call);
        }
        if (event.kind == EventKind::Ended) {
            CHECK(std::ranges::count(open, event.call) == 1);
            CHECK(std::ranges::count(ended, event.call) == 0 && event.end != CallEnd::None);
            ended.push_back(event.call);
        }
    }
    CHECK(!keyed && open.size() == ended.size());
}

struct Told {
    SimulatedStations on;
    EventFeed::Reader a = on.a.events();
    EventFeed::Reader b = on.b.events();
    std::string error;
};

}  // namespace

ULTRA_TEST(aCallIsToldOnceAndInOrderAtBothEnds) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.a.sendFile("W1AW", "file.bin", incompressible(3000), told.error));
    CHECK(on.a.call("W1AW", told.error));
    CHECK(on.runUntil(200.0, [&on] { return !on.b.log().entries().empty(); }));
    CHECK(on.runUntilIdle(300.0) && !on.runUntil(30.0, [] { return false; }));
    const Events a = drain(told.a);
    checkWhole(a);
    CHECK(a.front().kind == EventKind::Calling && a.front().peer == "W1AW");
    CHECK(place(a, EventKind::Keyed) < place(a, EventKind::Unkeyed));
    CHECK(place(a, EventKind::Unkeyed) < place(a, EventKind::Connected));
    CHECK(place(a, EventKind::Connected) < place(a, EventKind::Ended));
    CHECK(only(a, EventKind::Connected).placed && only(a, EventKind::Turn).call == 1);
    std::vector<Progress> steps;
    for (const Event& event : a)
        if (event.kind == EventKind::Item) steps.push_back(event.progress);
    CHECK(steps == std::vector({Progress::Sending, Progress::Delivered}));
    CHECK(only(a, EventKind::Ended).end == CallEnd::Over);
    const Events b = drain(told.b);
    checkWhole(b);
    CHECK(!only(b, EventKind::Connected).placed);
    const Event& received = only(b, EventKind::Received);
    CHECK(received.peer == "VE2ABC" && received.call == only(b, EventKind::Connected).call);
    CHECK(on.b.log().entry(received.entry).bytes.size() == 3000);
    CHECK(place(b, EventKind::Received) < place(b, EventKind::Ended));
}

// A frontend that looked away reads the same story as one that looked all the time.
ULTRA_TEST(aFrontendThatLooksAwayMissesNothing) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.a.sendText("W1AW", "hello", told.error) && on.a.call("W1AW", told.error));
    on.air.run(samplesFromSeconds(120.0));
    on.a.update();
    on.b.update();
    const Events a = drain(told.a);
    checkWhole(a);
    CHECK(place(a, EventKind::Keyed) < place(a, EventKind::Connected));
    CHECK(count(a, EventKind::Keyed) >= 2 && count(a, EventKind::Ended) == 1);
    const Events b = drain(told.b);
    checkWhole(b);
    CHECK(place(b, EventKind::Received) < place(b, EventKind::Ended));
    on.a.update();
    CHECK(drain(told.a).empty());
}

ULTRA_TEST(everyReaderHasTheWholeStreamFromItsOpening) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.a.call("W1AW", told.error) && drain(told.a).size() == 1);
    const EventFeed::Reader late = on.a.events();
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Connected; }));
    const Events first = drain(told.a);
    const Events second = drain(late);
    CHECK(!first.empty() && std::ranges::equal(first, second, {}, &Event::kind, &Event::kind));
}

ULTRA_TEST(anAbortEndsACallOnceAndSaysSo) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.a.sendFile("W1AW", "long.bin", incompressible(20'000), told.error));
    CHECK(on.a.call("W1AW", told.error));
    CHECK(on.runUntil(100.0, [&on] {
        return on.a.snapshot().call.phase == CallPhase::Connected && on.a.snapshot().transmitting;
    }));
    CHECK(on.a.abort(told.error) && !on.runUntil(5.0, [] { return false; }));
    const Events a = drain(told.a);
    checkWhole(a);
    CHECK(only(a, EventKind::Ended).end == CallEnd::Aborted);
    CHECK(a.back().kind == EventKind::Ended || a.back().kind == EventKind::Item);
    // The next call has a number of its own; turned off, it ends too.
    CHECK(on.a.call("W1AW", told.error));
    CHECK(on.runUntil(60.0, [&on] { return on.a.snapshot().transmitting; }));
    on.a.stopAtOnce();
    const Events next = drain(told.a);
    checkWhole(next);
    CHECK(only(next, EventKind::Ended).end == CallEnd::StationOff);
    CHECK(next.front().call > a.front().call);
}

ULTRA_TEST(anOfferIsToldWithItsEnd) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.b.setAnswering(session::Answering::Ask, told.error));
    CHECK(on.a.call("W1AW", told.error));
    CHECK(on.runUntil(60.0, [&on] { return !on.b.callers().empty(); }));
    Events b = drain(told.b);
    const std::optional<Offer> offer = only(b, EventKind::Offered).offer;
    CHECK(offer && offer->caller == "VE2ABC" && b.size() == 1 && b.front().snr_db);
    if (!offer) return;
    Offer stale = *offer;
    ++stale.seq;
    CHECK(!on.b.acceptCall(stale, told.error) && !on.b.refuseCall(stale, told.error));
    CHECK(on.b.acceptCall(*offer, told.error));
    CHECK(on.runUntil(200.0, [&on] { return on.b.snapshot().call.phase == CallPhase::Connected; }));
    b = drain(told.b);
    CHECK(count(b, EventKind::OfferGone) == 0 && only(b, EventKind::Connected).peer == "VE2ABC");
    CHECK(on.a.hangUp(told.error) && on.runUntilIdle(300.0));
    CHECK(on.runUntil(60.0, [&on] { return !on.b.snapshot().transmitting; }));
    // Refused, it is gone at once, and once.
    CHECK(on.a.call("W1AW", told.error));
    CHECK(on.runUntil(100.0, [&on] { return !on.b.callers().empty(); }));
    CHECK(on.b.refuseCall("VE2ABC", told.error) && !on.runUntil(60.0, [] { return false; }));
    b = drain(told.b);
    CHECK(count(b, EventKind::Offered) == 1 && only(b, EventKind::OfferGone).peer == "VE2ABC");
}

ULTRA_TEST(callsThatFailOrCrossEndOnceEach) {
    Told told;
    SimulatedStations& on = told.on;
    CHECK(on.a.call("K1ABC", told.error));
    CHECK(on.runUntil(400.0, [&on] { return on.a.snapshot().call.phase == CallPhase::Idle; }));
    CHECK(!on.runUntil(5.0, [] { return false; }));
    const Events alone = drain(told.a);
    checkWhole(alone);
    CHECK(only(alone, EventKind::Ended).end == CallEnd::NotTaken);
    static_cast<void>(drain(told.b));
    CHECK(on.a.sendText("W1AW", "from A", told.error) &&
          on.b.sendText("VE2ABC", "from B", told.error));
    CHECK(on.a.call("W1AW", told.error) && on.b.call("VE2ABC", told.error));
    CHECK(on.runUntil(
        300.0, [&on] { return !on.a.log().queued().empty() || !on.b.log().queued().empty(); }));
    CHECK(on.runUntilIdle(400.0) && !on.runUntil(30.0, [] { return false; }));
    const Events a = drain(told.a);
    const Events b = drain(told.b);
    checkWhole(a);
    checkWhole(b);
    const auto crossed = [](const Events& events) {
        return std::ranges::count(events, CallEnd::Crossed, &Event::end);
    };
    CHECK(crossed(a) + crossed(b) == 1);
}

}  // namespace ultra::app
