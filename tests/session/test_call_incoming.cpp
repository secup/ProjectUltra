// Answering::Ask (session.md, The operator accepts): a call is told to the operator and answered
// at the caller's next Connect once they accept, never before and never after it stopped calling.

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

using namespace harness;

namespace {

using Kind = CallEventKind;

// B asks its operator; A's first Connect is on the air and heard.
struct Rung {
    Station a;
    Station b;
    OnAir connect;

    explicit Rung(std::uint64_t seed = 1) : a(stationOf("VE2ABC", seed)), b(stationOf("W1AW", 2)) {
        b.control.takeCalls(Answering::Ask);
        CHECK(a.control.call(callsignOf("W1AW")));
        connect = a.transmit(0, b.hash).value_or(OnAir{});
        b.control.heard(heardOf(connect));
    }

    void accept() { b.control.acceptCall(callsignOf("VE2ABC"), connect.frame.seq, Band::Wide); }
    void refuse() { b.control.refuseCall(callsignOf("VE2ABC"), connect.frame.seq, Band::Wide); }

    // A hangs up and dials at once; its new Connect is heard by B.
    void dialAgain() {
        a.control.hangUp();
        (void)a.transmit(connect.end, b.hash);  // the hang-up's Ident, if it owed one
        CHECK(a.control.call(callsignOf("W1AW")));
        const std::uint16_t old = connect.frame.seq;
        connect = nextFrame(a, connect.end, b.hash).value_or(OnAir{});
        CHECK(connect.frame.seq != old);
        b.control.heard(heardOf(connect));
    }

    // A's next Connect, heard by B; false once A gave up.
    bool again() {
        const std::optional<OnAir> next = nextFrame(a, connect.end, b.hash);
        if (!next) return false;
        b.control.advance(next->start - 1);
        connect = *next;
        b.control.heard(heardOf(connect));
        return true;
    }
};

}  // namespace

ULTRA_TEST(anAskingStationTellsOfACallAndKeysNothing) {
    Rung r;
    CHECK(r.b.control.acceptance() == Acceptance::FirstContact);
    const std::optional<CallEvent> event = r.b.control.takeEvent();
    CHECK(event && event->kind == Kind::IncomingCall && event->peer == r.a.hash);
    CHECK(event && event->seq == r.connect.frame.seq);
    CHECK(event && event->incoming && event->incoming->caller == callsignOf("VE2ABC"));
    CHECK(event && event->incoming && event->incoming->band == Band::Wide);
    CHECK(r.b.control.state() == CallState::Idle && !r.b.control.takeJob());
    // Every Connect tells again, so a frontend that missed one still shows the call. One
    // reception read twice does not.
    CHECK(r.again());
    r.b.control.heard(heardOf(r.connect));
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall}));
}

ULTRA_TEST(anAcceptedCallIsAnsweredAtItsNextConnect) {
    Rung r;
    r.accept();
    CHECK(!r.b.control.takeJob());  // too late for the Connect already heard
    r.b.control.heard(heardOf(r.connect));
    CHECK(!r.b.control.takeJob());
    CHECK(r.again());
    CHECK(r.b.control.state() == CallState::Answered);
    const OnAir ack = r.b.transmit(r.connect.end, r.a.hash).value_or(OnAir{});
    CHECK(ack.decoded && std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    r.a.control.heard(heardOf(ack));
    CHECK(r.a.control.state() == CallState::Connected);
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall, Kind::Connected}));
}

ULTRA_TEST(aRefusedCallIsToldOnceAndNeverAnswered) {
    Rung r;
    r.refuse();
    r.refuse();
    r.accept();  // the refusal stands for this call
    while (r.again())
        CHECK(!r.b.control.takeJob());
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall, Kind::IncomingGone}));
    // A gave up; well past it, a new call is told anew.
    const SampleTime later = r.connect.end + samplesFromMs(300'000);
    r.b.control.advance(later);
    CHECK(eventsOf(r.b.control).empty());
    CHECK(r.a.control.call(callsignOf("W1AW")));
    r.connect = r.a.transmit(later, r.b.hash).value_or(OnAir{});
    r.b.control.heard(heardOf(r.connect));
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall}));
}

// An accept with no Connect after it must not answer a call that comes much later.
ULTRA_TEST(anAcceptExpiresWithTheCallItAnswered) {
    Rung r;
    r.accept();
    r.a.control.hangUp();
    const SampleTime later = r.connect.end + samplesFromMs(300'000);
    r.b.control.advance(later);
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall, Kind::IncomingGone}));
    (void)r.a.transmit(later, r.b.hash);  // the hang-up's Ident, if it owed one
    CHECK(r.a.control.call(callsignOf("W1AW")));
    r.connect = nextFrame(r.a, later, r.b.hash).value_or(OnAir{});
    r.b.control.heard(heardOf(r.connect));
    CHECK(r.b.control.state() == CallState::Idle);
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall}));
}

// The operator's word is on one call: the same station's next one, dialled before the old wait ran
// out, is told anew and answered only by a word of its own.
ULTRA_TEST(aNewDialFromTheSameStationIsANewCall) {
    for (const bool accepted : {true, false}) {
        Rung r;
        const std::uint16_t old = r.connect.frame.seq;
        if (accepted) {
            r.accept();
        } else {
            r.refuse();
        }
        r.dialAgain();
        CHECK(r.b.control.state() == CallState::Idle && !r.b.control.takeJob());
        CHECK((eventsOf(r.b.control) ==
               std::vector{Kind::IncomingCall, Kind::IncomingGone, Kind::IncomingCall}));
        // A click on the old call, late, decides nothing.
        r.b.control.acceptCall(callsignOf("VE2ABC"), old, Band::Wide);
        r.b.control.refuseCall(callsignOf("VE2ABC"), old, Band::Wide);
        CHECK(r.again() && r.b.control.state() == CallState::Idle);
        r.accept();
        CHECK(r.again() && r.b.control.state() == CallState::Answered);
    }
}

// A caller that started again repeats its seq: on the other band it is another call all the same,
// and a word on the first decides nothing on it.
ULTRA_TEST(theOperatorsWordNamesTheBandToo) {
    for (const bool accepted : {true, false}) {
        Rung r;
        const std::uint16_t seq = r.connect.frame.seq;
        Heard narrow = heardOf(r.connect);
        narrow.band = Band::Narrow;
        narrow.start = r.connect.end;
        r.b.control.heard(narrow);
        CHECK((eventsOf(r.b.control) ==
               std::vector{Kind::IncomingCall, Kind::IncomingGone, Kind::IncomingCall}));
        if (accepted) {
            r.accept();  // the wide call's
        } else {
            r.refuse();
        }
        CHECK(eventsOf(r.b.control).empty());
        narrow.start += narrow.samples + 1;
        r.b.control.heard(narrow);
        CHECK(r.b.control.state() == CallState::Idle);
        CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall}));
        r.b.control.acceptCall(callsignOf("VE2ABC"), seq, Band::Narrow);
        narrow.start += narrow.samples + 1;
        r.b.control.heard(narrow);
        CHECK(r.b.control.state() == CallState::Answered);
    }
}

// A caller whose short attempt went unanswered holds its first retry for the Ident of a callee that
// might have answered. Its accepted call outlasts that hold and one lost Connect, in every slot.
ULTRA_TEST(anAcceptOutlastsTheHoldBehindAShortAttempt) {
    for (std::uint64_t seed = 1; seed <= 16; ++seed) {
        Station a = shortStation("VE2ABC", seed);
        Station b = stationOf("W1AW", 2);
        b.control.takeCalls(Answering::Ask);
        CHECK(a.control.call(callsignOf("W1AW")));
        const OnAir signature = a.transmit(0, b.hash).value_or(OnAir{});
        const OnAir first = nextFrame(a, signature.end, b.hash).value_or(OnAir{});
        CHECK(std::holds_alternative<wire::Connect>(first.frame.body));
        b.control.heard(heardOf(first));
        b.control.acceptCall(callsignOf("VE2ABC"), first.frame.seq, Band::Wide);
        const OnAir lost = nextFrame(a, first.end, b.hash).value_or(OnAir{});
        const OnAir third = nextFrame(a, lost.end, b.hash).value_or(OnAir{});
        CHECK(third.decoded);
        b.control.advance(third.start - 1);
        b.control.heard(heardOf(third));
        CHECK(b.control.state() == CallState::Answered);
        CHECK((eventsOf(b.control) == std::vector{Kind::IncomingCall}));
    }
}

// What the operator is told holds for the caller's real back-off, and one Connect lost on the way
// does not end the wait.
ULTRA_TEST(theNextConnectComesNoEarlierThanTold) {
    for (std::uint64_t seed = 1; seed <= 16; ++seed) {
        Rung r(seed);
        const std::optional<CallEvent> told = r.b.control.takeEvent();
        const std::optional<OnAir> lost = nextFrame(r.a, r.connect.end, r.b.hash);
        CHECK(told && told->incoming && lost && lost->start >= told->incoming->next_call_at);
        if (!lost) return;
        r.connect = *lost;
        CHECK(r.again());
        CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall}));
    }
}

ULTRA_TEST(aCallOfItsOwnOrANewModeEndsTheWait) {
    Rung dials;
    CHECK(dials.b.control.call(callsignOf("K1JT")));
    CHECK((eventsOf(dials.b.control) ==
           std::vector{Kind::IncomingCall, Kind::IncomingGone, Kind::Calling}));
    Rung stops;
    stops.b.control.takeCalls(Answering::Off);
    CHECK((eventsOf(stops.b.control) == std::vector{Kind::IncomingCall, Kind::IncomingGone}));
    stops.accept();
    CHECK(stops.again() && stops.b.control.state() == CallState::Idle);
    CHECK(eventsOf(stops.b.control).empty());
}

// Two callers wait at once: accepting one answers it alone, and ends the other's wait.
ULTRA_TEST(eachCallerWaitsOnItsOwn) {
    Rung r;
    Station c = stationOf("K1JT", 3);
    CHECK(c.control.call(callsignOf("W1AW")));
    const OnAir other = c.transmit(r.connect.end, r.b.hash).value_or(OnAir{});
    r.b.control.heard(heardOf(other));
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall, Kind::IncomingCall}));
    r.accept();
    const std::optional<OnAir> next = nextFrame(c, other.end, r.b.hash);
    CHECK(next.has_value());
    if (next) r.b.control.heard(heardOf(*next));
    CHECK(r.b.control.state() == CallState::Idle);
    CHECK(r.again());
    CHECK(r.b.control.state() == CallState::Answered && r.b.control.peer() == r.a.hash);
    CHECK((eventsOf(r.b.control) == std::vector{Kind::IncomingCall, Kind::IncomingGone}));
}

// A short call's signature names no caller: it stays unanswered, and the caller's full Connect
// follows with its callsign.
ULTRA_TEST(aShortCallIsToldByItsFullConnect) {
    Station a = shortStation("VE2ABC", 1);
    Station b = shortStation("W1AW", 2);
    b.control.takeCalls(Answering::Ask);
    CHECK(!b.control.takesSignatureCalls());
    CHECK(a.control.call(callsignOf("W1AW")));
    const OnAir signature = a.transmit(0, b.hash).value_or(OnAir{});
    const OnAir connect = nextFrame(a, signature.end, b.hash).value_or(OnAir{});
    CHECK(connect.decoded && std::holds_alternative<wire::Connect>(connect.frame.body));
    b.control.heard(heardOf(connect));
    const std::optional<CallEvent> event = b.control.takeEvent();
    CHECK(event && event->incoming && event->incoming->caller == callsignOf("VE2ABC"));
}

}  // namespace ultra::session
