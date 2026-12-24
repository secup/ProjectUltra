// The callsigns inside a long call (docs/design/session.md, Inside a long contact): the DATA's
// sender names itself before its interval runs out, and the callee names itself in answer.

#include <optional>
#include <variant>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "session/call_naming.hpp"
#include "wire/control_frame.hpp"

namespace ultra::session {

using namespace harness;

namespace {

constexpr SampleTime kEvery = samplesFromMs(600'000);
constexpr SampleTime kRoom = samplesFromMs(60'000);

struct LongCall {
    Station a;
    Station b = stationOf("W1AW", 2);
    SampleTime up = 0;  // when A may key its first burst
};

LongCall longCall(SampleTime every = kEvery) {
    CallSettings settings = settingsFor("VE2ABC", 1);
    settings.identify_every = every;
    LongCall c{.a = Station{CallControl(settings), wire::hashCallsign(settings.me)}};
    c.b.control.takeCalls(Answering::Automatic);
    c.a.control.call(callsignOf("W1AW"));
    const OnAir connect = c.a.transmit(0, c.b.hash).value_or(OnAir{});
    c.b.control.heard(heardOf(connect));
    const OnAir ack = c.b.transmit(connect.end, c.a.hash).value_or(OnAir{});
    c.a.control.heard(heardOf(ack));
    c.up = c.a.control.peerFreeAt();
    return c;
}

bool named(const std::optional<OnAir>& air, const char* station) {
    if (!air) return false;
    const auto* ident = std::get_if<wire::Ident>(&air->frame.body);
    return ident != nullptr && ident->station == callsignOf(station);
}

}  // namespace

// The interval counts from the sender's first key-down without its callsign, not from its last.
ULTRA_TEST(theSenderNamesItselfWhenItsNextChanceWouldBeTooLate) {
    LongCall c = longCall();
    const SampleTime first = c.up + samplesFromMs(10'000);
    CHECK(!c.a.control.nameDue(first + kEvery, kRoom, true));  // nothing keyed since its Connect
    c.a.control.keyedWithoutCallsign(first);
    c.a.control.keyedWithoutCallsign(first + kEvery / 2);
    CHECK(!c.a.control.nameDue(first + kEvery - kRoom, kRoom, true));
    CHECK(c.a.control.nameDue(first + kEvery - kRoom + 1, kRoom, true));
}

ULTRA_TEST(noIdentGoesInsideACallWithoutAnInterval) {
    LongCall c = longCall(0);
    c.a.control.keyedWithoutCallsign(c.up);
    CHECK(!c.a.control.nameDue(c.up + 10 * kEvery, kRoom, true));
}

// One Ident each way, and the sender's next burst follows the callee's recovery.
ULTRA_TEST(theCalleeNamesItselfInAnswer) {
    LongCall c = longCall();
    c.a.control.keyedWithoutCallsign(c.up);
    c.b.control.keyedWithoutCallsign(c.up);
    const SampleTime next = c.up + kEvery;
    CHECK(c.a.control.nameDue(next, kRoom, true));
    c.a.control.nameInCall(next);
    const std::optional<OnAir> mine = c.a.transmit(next, c.b.hash);
    CHECK(named(mine, "VE2ABC"));
    if (!mine) return;
    CHECK(mine->start == next);
    // Unheard, the answer's latest end holds the sender.
    const SampleTime frame = CallControl::longFrameSamples(Band::Wide);
    const auto window = link::replyWindow(mine->end, kDeafAfter, kReplySlack);
    CHECK(c.a.control.namingOver() == link::afterLatestAnswer(window, frame, kDeafAfter));

    c.b.control.heard(heardOf(*mine));
    const std::optional<OnAir> theirs = c.b.transmit(mine->end, c.a.hash);
    CHECK(named(theirs, "W1AW"));
    if (!theirs) return;
    CHECK(theirs->start == link::replyNotBefore(mine->end, kDeafAfter));
    c.a.control.heard(heardOf(*theirs));
    CHECK(c.a.control.namingOver() == link::replyNotBefore(theirs->end, kDeafAfter));
    // Answered: a burst later nothing is due, and neither keys an answer to the answer.
    c.a.control.keyedWithoutCallsign(theirs->end + kRoom);
    CHECK(!c.a.control.nameDue(theirs->end + 2 * kRoom, kRoom, true));
    CHECK(!c.a.control.nextJob() && !c.b.control.nextJob());
}

// The callee may have missed the Ident, and would go on keying ACKs unnamed: the sender asks ahead
// of every burst until it is answered. While its bursts go unanswered they come first.
ULTRA_TEST(anUnansweredIdentGoesAheadOfEveryBurst) {
    LongCall c = longCall();
    c.a.control.keyedWithoutCallsign(c.up);
    SampleTime next = c.up + kEvery;
    std::optional<OnAir> last;
    for (int ask = 0; ask < 4; ++ask) {
        CHECK(c.a.control.nameDue(next, kRoom, true));
        CHECK(c.a.control.nameDue(next, kRoom, false) == (ask == 0));
        c.a.control.nameInCall(next);
        last = c.a.transmit(next, c.b.hash);
        CHECK(named(last, "VE2ABC"));
        next = c.a.control.namingOver();
        CHECK(!c.a.control.nameDue(next, kRoom, true));  // a burst goes in between
        c.a.control.keyedWithoutCallsign(next + kRoom);
        next += 2 * kRoom;
    }
    if (!last) return;
    c.b.control.heard(heardOf(*last));
    const std::optional<OnAir> theirs = c.b.transmit(last->end, c.a.hash);
    CHECK(named(theirs, "W1AW"));
    if (!theirs) return;
    c.a.control.heard(heardOf(*theirs));
    CHECK(!c.a.control.nameDue(next, kRoom, true));
}

// Early in a call an Ident is one whose sender expects an ACK behind its next burst.
ULTRA_TEST(anEarlyIdentIsNotAnswered) {
    for (const bool late : {false, true}) {
        LongCall c = longCall();
        const SampleTime free = c.b.control.peerFreeAt();
        const SampleTime start = free + kNamingAfter - (late ? 0 : 1);
        const auto seq = c.b.control.callSeq();
        const wire::ControlFrame ident{seq, c.a.hash, c.b.hash,
                                       wire::Ident{callsignOf("VE2ABC"), callsignOf("W1AW")}};
        c.b.control.heard(Heard{ident, Band::Wide, start, 1'000});
        CHECK(c.b.control.nextJob().has_value() == late);
    }
}

// A hang-up while the answer may still come waits for it.
ULTRA_TEST(aHangUpLeavesRoomForTheCalleesIdent) {
    LongCall c = longCall();
    c.a.control.keyedWithoutCallsign(c.up);
    const SampleTime next = c.up + kEvery;
    c.a.control.nameInCall(next);
    CHECK(c.a.control.takeJob().has_value());
    c.a.control.hangUp();  // the Ident is on the air, unreported
    const SampleTime end = next + CallControl::longFrameSamples(Band::Wide);
    const auto window = link::replyWindow(end, kDeafAfter, kReplySlack);
    const SampleTime frame = CallControl::longFrameSamples(Band::Wide);
    CHECK(c.a.control.nextJobAt() >= link::afterLatestAnswer(window, frame, kDeafAfter));
}

}  // namespace ultra::session
