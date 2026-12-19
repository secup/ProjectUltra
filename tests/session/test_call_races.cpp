// The CONNECT exchange when work from different attempts or calls overlaps (Codex's review of the
// first CallControl): stale reports, retries overtaken by their answer, the announced deaf-after,
// duplicate and old receptions, and seeds (call_harness.hpp).

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "session/call_control.hpp"
#include "wire/field_widths.hpp"

namespace ultra::session {

using namespace harness;

// The lower station's Connect finishes while our signature is queued or already
// taken. A late report must protect the answer turn without reopening the signature.
ULTRA_TEST(aCrossedFullCallRetiresEvenAnUnreportedSignature) {
    for (const bool taken : {false, true}) {
        Station higher = shortStation("W1AW", 1);
        Station lower = stationOf("VE2ABC", 2);
        CHECK(higher.hash.value > lower.hash.value);
        CHECK(lower.control.call(callsignOf("W1AW")));
        const auto crossing = lower.transmit(0, higher.hash).value_or(OnAir{});
        CHECK(crossing.decoded);
        CHECK(higher.control.call(callsignOf("VE2ABC")));
        const auto signature = higher.control.nextJob();
        CHECK(signature && signature->kind == ControlJob::CallSignature);
        SampleTime after = crossing.end;
        if (taken) {
            const auto job = higher.control.takeJob();
            CHECK(job);
            if (!job) return;
            after = airOf(*job, crossing.end, wire::publicKey()).end;
        }
        higher.control.heard(heardOf(crossing));
        if (taken) higher.control.sent(Sent{after, after + kDeafAfter});
        CHECK(!higher.control.answerWindow() && !higher.control.acceptanceCode());
        const auto full = higher.control.nextJob();
        CHECK(full && full->kind == ControlJob::Connect);
        const auto due = higher.control.nextJobAt();
        CHECK(due && *due >= after + kDeafAfter + kReplyGuard);
        if (taken) CHECK(due && *due > after + kDeafAfter + kReplySlack);
        const auto request = higher.transmit(after, lower.hash);
        CHECK(request && request->decoded &&
              std::holds_alternative<wire::Connect>(request->frame.body));
        CHECK(!higher.control.nextJob());
    }
}

ULTRA_TEST(aStaleReportChangesNothing) {
    // B answers A, hangs up before the answer's report, then answers C: A's late report must not
    // connect B to C. The answer to A was on the air, so A gets its Disconnect first.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    Station c = stationOf("K1ABC", 3);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    c.control.call(callsignOf("W1AW"));
    const OnAir from_a = a.transmit(0, b.hash).value_or(OnAir{});
    const OnAir from_c = c.transmit(from_a.end, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(from_a));
    const std::optional<tx::TxJob> answer_a = b.control.takeJob();  // taken, not yet reported
    CHECK(answer_a.has_value());
    b.control.hangUp();
    b.control.heard(heardOf(from_c));
    CHECK(b.control.state() == CallState::Answered && b.control.peer() == c.hash);
    (void)eventsOf(b.control);
    b.control.sent(Sent{from_c.end, from_c.end + kDeafAfter});  // A's answer's report
    CHECK(b.control.state() == CallState::Answered);
    CHECK(eventsOf(b.control).empty());
    const OnAir bye = b.transmit(from_c.end, a.hash).value_or(OnAir{});
    CHECK(bye.decoded && std::holds_alternative<wire::Disconnect>(bye.frame.body));
    CHECK(bye.frame.to == a.hash && b.control.state() == CallState::Answered);
    // C's own answer still connects, its report in order behind A's.
    const OnAir to_c = b.transmit(bye.end, c.hash).value_or(OnAir{});
    CHECK(to_c.decoded && b.control.state() == CallState::Connected);
}

ULTRA_TEST(aHangUpWithTheAnswerOnTheAirStillEndsTheCall) {
    // The caller will hear the answer already on the air and connect: the answerer's hang-up
    // follows it with a Disconnect, and the caller ends the call. An answer not yet taken dies
    // unsent, and nothing follows it.
    for (const bool on_air : {true, false}) {
        Station a = stationOf("VE2ABC", 1);
        Station b = stationOf("W1AW", 2);
        b.control.takeCalls(true);
        a.control.call(callsignOf("W1AW"));
        const OnAir from_a = a.transmit(0, b.hash).value_or(OnAir{});
        b.control.heard(heardOf(from_a));
        std::optional<OnAir> answer;
        SampleTime start = from_a.end + kDeafAfter + kReplyGuard;
        if (on_air) {  // keyed: taken, then the report after the hang-up
            const std::optional<tx::TxJob> job = b.control.takeJob();
            CHECK(job.has_value());
            if (!job) continue;
            answer = airOf(*job, start, wire::callPairKey(b.hash, a.hash, b.control.keys().callee));
            start = answer->end + kDeafAfter;
        }
        b.control.hangUp();
        if (answer) b.control.sent(Sent{answer->end, answer->end + kDeafAfter});
        const std::optional<OnAir> next = b.transmit(start, a.hash);
        CHECK(next.has_value() == on_air);
        if (!answer || !next) continue;
        a.control.heard(heardOf(*answer));
        CHECK(a.control.state() == CallState::Connected);
        CHECK(std::holds_alternative<wire::Disconnect>(next->frame.body));
        a.control.heard(heardOf(*next));
        CHECK(a.control.state() == CallState::Idle);
    }
}

ULTRA_TEST(anAnswerDuringTheBackoffCancelsTheRetry) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    // A decides past its deadline before the answer's event reaches it, then hears it.
    a.control.advance(ack.end + 4 * kReplySlack);
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected);
    for (SampleTime t = ack.end; t < ack.end + 200 * kReplySlack; t += kReplySlack)
        a.control.advance(t);
    CHECK(!a.control.takeJob());  // no retry, queued or due
}

// The deaf-after a station's frames announce, the one shared definition its peer and an observer
// of the air time replies from: whole 10 ms ticks, rounded up, so never shorter than the bound.
ULTRA_TEST(theAnnouncedDeafAfterIsTheBoundInWholeTicksRoundedUp) {
    constexpr SampleTime kTick = samplesFromMs(wire::kDeafTickMs);
    static_assert(announcedDeafAfter(0) == 0);
    static_assert(announcedDeafAfter(1) == kTick);
    static_assert(announcedDeafAfter(kTick) == kTick);
    static_assert(announcedDeafAfter(4801) == 5280);
    static_assert(announcedDeafAfter(kMaxDeafAfter) == kMaxDeafAfter);
    for (SampleTime d = 0; d <= 3 * kTick; ++d) {
        const SampleTime announced = announcedDeafAfter(d);
        CHECK(announced >= d && announced < d + kTick && announced % kTick == 0);
    }
}

ULTRA_TEST(theDeadlineWaitsForTheAnnouncedDeafAfter) {
    // Actual deaf time 4801 samples is announced as 110 ms (5280): the answer comes 5280 + G after
    // the Connect, and with no slack the caller must still be waiting.
    CallSettings settings = settingsFor("VE2ABC", 1);
    settings.deaf_after = 4801;
    settings.reply_slack = 0;
    Station a{CallControl(settings), wire::hashCallsign(settings.me), 4801};
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    CHECK(ack.start == connect.end + 5280 + kReplyGuard);
    a.control.advance(ack.start);
    CHECK(a.control.state() == CallState::Calling && !a.control.takeJob());
    a.control.heard(heardOf(ack));
    CHECK(a.control.state() == CallState::Connected);
}

ULTRA_TEST(oneReceptionIsAnsweredOnce) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    b.control.heard(heardOf(connect));  // the same chirp delivered twice
    CHECK(b.control.takeJob().has_value());
    CHECK(!b.control.takeJob());
}

ULTRA_TEST(anOlderConnectCannotReopenTheCall) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir newer = a.transmit(1000000, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(newer));
    (void)b.transmit(newer.end, a.hash);
    OnAir older = newer;  // a Connect of an earlier call, heard late
    older.frame.seq = static_cast<std::uint16_t>(newer.frame.seq + 7);
    older.start = newer.start - 500000;
    b.control.heard(heardOf(older));
    CHECK(b.control.state() == CallState::Connected && !b.control.takeJob());
    CHECK(b.control.callSeq() == newer.frame.seq);
    OnAir renewed = older;  // the same, after the newest: the peer called anew
    renewed.start = newer.end + 1000000;
    b.control.heard(heardOf(renewed));
    CHECK(b.control.state() == CallState::Answered && b.control.takeJob().has_value());
    // Another call with the same peer and acceptance: only its seq says so (the engine's session
    // boundary, Codex on #133).
    CHECK(b.control.acceptance() == Acceptance::FromPeer && b.control.peer() == a.hash);
    CHECK(b.control.callSeq() == renewed.frame.seq);
}

ULTRA_TEST(stationsGivenOneSeedDrawApart) {
    Station a = stationOf("VE2ABC", 5);
    Station b = stationOf("W1AW", 5);
    a.control.call(callsignOf("K1ABC"));
    b.control.call(callsignOf("K1ABC"));
    const wire::StationHash k = wire::hashCallsign(callsignOf("K1ABC"));
    CHECK(a.transmit(0, k).value_or(OnAir{}).frame.seq !=
          b.transmit(0, k).value_or(OnAir{}).frame.seq);
}

ULTRA_TEST(aDisconnectOfAnotherExchangeIsIgnored) {
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    a.control.hangUp();
    OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    bye.frame.seq = static_cast<std::uint16_t>(bye.frame.seq + 1);
    b.control.heard(heardOf(bye));
    CHECK(b.control.state() == CallState::Connected);
}

ULTRA_TEST(aLostFinalAnswerLeavesOnlyTheAnswererConnected) {
    // Every ConnectAck lost: B connects once and answers every retry, A fails after its attempts.
    // (B's own timeout comes with the link, M3.)
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    SampleTime now = 0;
    int answers = 0;
    while (const std::optional<OnAir> connect = nextFrame(a, now, b.hash)) {
        b.control.heard(heardOf(*connect));
        const std::optional<OnAir> ack = b.transmit(connect->end, a.hash);
        answers += ack.has_value() ? 1 : 0;
        now = ack ? ack->end : connect->end;
    }
    CHECK(answers == 6);
    CHECK((eventsOf(a.control) == std::vector{CallEventKind::Calling, CallEventKind::CallFailed}));
    CHECK((eventsOf(b.control) == std::vector{CallEventKind::Connected}));
    CHECK(!a.control.takeJob());
}

ULTRA_TEST(aRedialStillTearsDownTheCallBefore) {
    // From Codex's review: hang up on B and call C before any job is taken. B still gets its
    // Disconnect (B's seq), first; C's Connect follows.
    Station a = stationOf("VE2ABC", 1);
    Station b = stationOf("W1AW", 2);
    b.control.takeCalls(true);
    a.control.call(callsignOf("W1AW"));
    const OnAir connect = a.transmit(0, b.hash).value_or(OnAir{});
    b.control.heard(heardOf(connect));
    const OnAir ack = b.transmit(connect.end, a.hash).value_or(OnAir{});
    a.control.heard(heardOf(ack));
    a.control.hangUp();
    a.control.call(callsignOf("K1ABC"));
    const OnAir bye = a.transmit(ack.end, b.hash).value_or(OnAir{});
    CHECK(bye.decoded && std::holds_alternative<wire::Disconnect>(bye.frame.body));
    CHECK(bye.frame.seq == connect.frame.seq);
    b.control.heard(heardOf(bye));
    CHECK(b.control.state() == CallState::Idle);
    const wire::StationHash c = wire::hashCallsign(callsignOf("K1ABC"));
    const OnAir to_c = a.transmit(bye.end, c).value_or(OnAir{});
    CHECK(to_c.decoded && std::holds_alternative<wire::Connect>(to_c.frame.body));
    CHECK(to_c.start >= bye.end && a.control.state() == CallState::Calling);
}

}  // namespace ultra::session
