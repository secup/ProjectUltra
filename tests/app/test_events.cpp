// The controller's one stream of events: each once, in its place, and one end for every call.

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <optional>
#include <string>
#include <vector>

#include "app/call_tracker.hpp"
#include "app/contact_log.hpp"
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

namespace {

// Item by item, whatever came in while nobody looked: the text, and the call it came in.
void checkReceived(const SimulatedStations& on, const Events& events,
                   const std::vector<std::vector<std::string>>& calls) {
    std::vector<std::uint32_t> numbers;
    for (const Event& event : events)
        if (event.kind == EventKind::Connected) numbers.push_back(event.call);
    CHECK(numbers.size() == calls.size());
    std::vector<std::vector<std::string>> texts(numbers.size());
    for (const Event& event : events) {
        if (event.kind != EventKind::Received) continue;
        const auto call = std::ranges::find(numbers, event.call);
        CHECK(call != numbers.end() && event.peer == "VE2ABC");
        if (call == numbers.end()) continue;
        const std::vector<std::uint8_t>& bytes = on.b.log().entry(event.entry).bytes;
        texts.at(static_cast<std::size_t>(call - numbers.begin()))
            .emplace_back(bytes.begin(), bytes.end());
    }
    CHECK(texts == calls);
    // Each before its own call's end.
    std::uint32_t received = 0;
    for (const Event& event : events) {
        if (event.kind == EventKind::Received) received = event.call;
        CHECK(event.kind != EventKind::Ended || received == event.call);
    }
}

// A sends each call's texts, and B's frontend does not look.
void sendUnseen(Told& told, const std::vector<std::vector<std::string>>& calls) {
    SimulatedStations& on = told.on;
    for (const std::vector<std::string>& texts : calls) {
        for (const std::string& text : texts)
            CHECK(on.a.sendText("W1AW", text, told.error));
        CHECK(on.a.call("W1AW", told.error));
        for (int look = 0; look < 6000 && on.a.snapshot().call.phase != CallPhase::Idle; ++look) {
            on.air.run(samplesFromMs(50));
            on.a.update();
        }
        CHECK(on.a.snapshot().call.phase == CallPhase::Idle);
        on.air.run(samplesFromSeconds(40.0));  // B ends its side, and signs
        on.a.update();
    }
}

}  // namespace

ULTRA_TEST(whatTwoCallsBroughtUnseenIsBookedToEach) {
    Told told;
    const std::vector<std::vector<std::string>> calls{{"one"}, {"two"}};
    sendUnseen(told, calls);
    told.on.b.update();
    const Events b = drain(told.b);
    checkWhole(b);
    checkReceived(told.on, b, calls);
}

// However many wait, and also when the station is turned off at the first look.
ULTRA_TEST(noReceivedItemIsLostToALateLook) {
    const std::vector<std::vector<std::string>> calls{{"1", "2", "3", "4", "5", "6"}, {"7", "8"}};
    for (const bool stopped : {false, true}) {
        Told told;
        sendUnseen(told, calls);
        if (stopped)
            told.on.b.stopAtOnce();
        else
            told.on.b.update();
        const Events b = drain(told.b);
        checkWhole(b);
        checkReceived(told.on, b, calls);
    }
}

// Its event is gone, or late: the item names its call itself.
ULTRA_TEST(anItemIsBookedByItsOwnCall) {
    ContactLog log;
    EventFeed feed;
    const EventFeed::Reader reader = feed.open();
    CallTracker tracker(log, feed);
    const wire::Callsign from = wire::makeCallsign("VE2ABC").value_or(wire::Callsign{});
    const auto tell = [&](engine::StationEventKind kind, std::uint16_t seq) {
        engine::StationEvent event{};
        event.kind = kind;
        event.peer = wire::hashCallsign(from);
        event.seq = seq;
        tracker.take(event);
    };
    const auto booked = [&](std::uint16_t seq) {
        tracker.received({.peer = wire::hashCallsign(from), .seq = seq, .from = from});
        return reader->back().call;
    };
    tell(engine::StationEventKind::Connected, 11);
    const std::uint32_t first = reader->back().call;
    tell(engine::StationEventKind::Disconnected, 11);
    tell(engine::StationEventKind::Connected, 12);
    const std::uint32_t second = reader->back().call;
    CHECK(first != second && booked(11) == first && booked(12) == second);
    CHECK(booked(13) == 0 && reader->back().peer == "VE2ABC" && log.entries().size() == 3);
}

// A call that was held back or silenced, and one that nobody answered: three ends.
ULTRA_TEST(aCallThatFailsSaysWhatStoodInItsWay) {
    using session::CallFailure;
    for (const auto& [failure, end] :
         {std::pair{CallFailure::FrequencyBusy, CallEnd::FrequencyBusy},
          std::pair{CallFailure::NoAudio, CallEnd::NoAudio},
          std::pair{CallFailure::None, CallEnd::NotPlaced}}) {
        ContactLog log;
        EventFeed feed;
        const EventFeed::Reader reader = feed.open();
        CallTracker tracker(log, feed);
        const wire::Callsign to = wire::makeCallsign("W1AW").value_or(wire::Callsign{});
        const std::uint32_t number = tracker.newNumber();
        tracker.dialled(number, to, {});
        engine::StationEvent event{};
        event.kind = engine::StationEventKind::CallFailed;
        event.peer = wire::hashCallsign(to);
        event.dial = number;
        event.call_failure = failure;
        tracker.take(event);
        CHECK(reader->back().kind == EventKind::Ended && reader->back().end == end);
        CHECK(tracker.notices().back().find("did not take") == std::string::npos);
    }
}

// The caller proves its name after the call is up, and the call is over at the first look.
ULTRA_TEST(aCallersNameIsToldHoweverLateTheLook) {
    Told told;
    sendUnseen(told, {{"hello"}});
    told.on.b.update();
    const Events b = drain(told.b);
    CHECK(only(b, EventKind::Ended).peer == "VE2ABC");
    if (only(b, EventKind::Connected).peer.empty()) {
        CHECK(only(b, EventKind::Named).peer == "VE2ABC");
        CHECK(place(b, EventKind::Connected) < place(b, EventKind::Named));
        CHECK(place(b, EventKind::Named) < place(b, EventKind::Ended));
    }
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

// The engine's state may be a step ahead of its events: an answer under way becomes the call that
// Connected tells of a moment later, and is not over in between.
ULTRA_TEST(anAnswerStandsUntilItsCallIsUpOrTheEngineIsIdle) {
    ContactLog log;
    EventFeed feed;
    CallTracker tracker(log, feed);
    engine::StationStatus now{};
    now.call = session::CallState::Answered;
    tracker.look(now);
    CHECK(tracker.status().answers);
    now.call = session::CallState::Connected;
    tracker.look(now);
    CHECK(tracker.status().answers && tracker.status().phase == CallPhase::Idle);
    engine::StationEvent up{};
    up.kind = engine::StationEventKind::Connected;
    tracker.take(up);
    tracker.look(now);
    CHECK(!tracker.status().answers && tracker.status().phase == CallPhase::Connected);
}

}  // namespace ultra::app
