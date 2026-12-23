// The CONNECT exchange when work from different attempts or calls overlaps: stale reports,
// retries overtaken by their answer, the announced deaf-after, duplicate and old receptions, and
// seeds (call_harness.hpp).

#include <cstdint>
#include <optional>
#include <variant>
#include <vector>

#include "base/sample_time.hpp"
#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"
#include "wire/field_widths.hpp"

namespace ultra::session {

using namespace harness;

namespace {

ShortExchange queuedRequest(Station& caller, Station& peer) {
    peer.control.takeCalls(true);
    CHECK(caller.control.call(callsignOf("W1AW")));
    ShortExchange x;
    x.call = caller.transmit(0, peer.hash).value_or(OnAir{});
    CHECK(hearSignature(peer.control, x.call, wire::SignatureKind::Call, peer.hash, kFrame3));
    x.answer = peer.transmit(x.call.end, wire::kNoStation).value_or(OnAir{});
    caller.control.advance(x.answer.start);
    CHECK(hearSignature(caller.control, x.answer, wire::SignatureKind::Answer, peer.hash, kFrame4));
    return x;
}

// The peer hears the whole request at its actual start. Delay only the caller's
// playout report so session can see the two notifications in either order.
ShortExchange unreportedRequest(Station& caller, Station& peer) {
    auto x = queuedRequest(caller, peer);
    const auto job = caller.control.takeJob();
    CHECK(job && caller.control.acceptanceCode() == kFrame4);
    if (!job) return x;
    const auto key = wire::callPairKey(caller.hash, peer.hash, caller.control.keys().callee);
    x.request = airOf(*job, job->not_before, key);
    CHECK(x.request.decoded && std::holds_alternative<wire::ShortConnect>(x.request.frame.body));
    caller.ready = x.request.end + caller.deaf_after;
    peer.control.heard(heardOf(x.request));
    x.accept = peer.transmit(x.request.end, caller.hash).value_or(OnAir{});
    CHECK(x.accept.decoded && std::holds_alternative<wire::ShortConnectAck>(x.accept.frame.body));
    CHECK(x.accept.frame.seq == x.request.frame.seq && x.accept.start >= caller.ready);
    return x;
}

}  // namespace

ULTRA_TEST(aShortAnswerAndItsRequestReportConnectOnceInEitherOrder) {
    for (const bool report_first : {true, false}) {
        Station caller = shortStation("VE2ABC", 1);
        Station peer = shortStation("W1AW", 2);
        const auto x = unreportedRequest(caller, peer);
        const Sent report{x.request.end, caller.ready, true, x.request.end};
        if (report_first) caller.control.sent(report);
        caller.control.advance(x.accept.start);
        caller.control.heard(heardOf(x.accept));
        const auto generation = caller.control.setupGeneration();
        if (!report_first) caller.control.sent(report);
        caller.control.advance(x.accept.end);  // past the request's reply deadline

        CHECK(caller.control.state() == CallState::Connected && !caller.control.acceptanceCode());
        CHECK((eventsOf(caller.control) ==
               std::vector{CallEventKind::Calling, CallEventKind::Connected}));
        const auto setup = caller.control.takeSetup();
        CHECK(setup && setup->role == CallRole::Caller && setup->peer == peer.hash &&
              setup->seq == x.request.frame.seq && setup->peer_frame_start == x.accept.start);
        CHECK(setup && setup->generation == caller.control.setupGeneration());
        CHECK(!generation || generation == caller.control.setupGeneration());
        CHECK(!caller.control.takeSetup());
        const auto free = link::replyNotBefore(x.accept.end, peer.deaf_after);
        CHECK(setup && setup->peer_free_at == free && caller.control.peerFreeAt() == free);
        // The answer accounts for this turn. No wait for a second possible answer.
        CHECK(caller.control.nextJobAt() == free);
        const auto ident = caller.transmit(x.accept.end, peer.hash);
        CHECK(ident && ident->decoded && ident->start == free &&
              std::holds_alternative<wire::Ident>(ident->frame.body));
        CHECK(!caller.control.nextJob());
    }
}

// The same seed reproduces a prior exchange's sequence. Its genuine frame 4
// matches every field, but this caller's frame 3 is still revocable.
ULTRA_TEST(aShortAnswerCannotConnectBeforeTheRequestIsTaken) {
    Station previous = shortStation("VE2ABC", 1);
    Station answerer = shortStation("W1AW", 2);
    const auto prior = unreportedRequest(previous, answerer);
    Station caller = shortStation("VE2ABC", 1);
    Station peer = shortStation("W1AW", 2);
    const auto current = queuedRequest(caller, peer);
    CHECK(current.answer.air == prior.answer.air);
    CHECK(caller.control.callSeq() == prior.accept.frame.seq);
    CHECK(prior.accept.frame.from == peer.hash && prior.accept.frame.to == caller.hash);
    const auto due = caller.control.nextJobAt();
    CHECK(due);
    caller.control.heard(heardOf(prior.accept));
    CHECK(caller.control.state() == CallState::Calling);
    CHECK(!caller.control.setupGeneration() && !caller.control.takeSetup());
    CHECK(caller.control.nextJobAt() == due);
    const auto job = caller.control.nextJob();
    CHECK(job && job->kind == ControlJob::ShortConnect && job->code == kFrame3);
    const auto sent = caller.transmit(prior.accept.end, peer.hash);
    CHECK(sent && sent->decoded && sent->air == prior.request.air);
    CHECK(caller.control.state() == CallState::Calling && !caller.control.takeSetup());
    CHECK((eventsOf(caller.control) == std::vector{CallEventKind::Calling}));
}

ULTRA_TEST(aLateRequestReportCannotValidateAStaleShortAnswer) {
    Station caller = shortStation("VE2ABC", 1);
    Station peer = shortStation("W1AW", 2);
    const auto x = unreportedRequest(caller, peer);
    auto stale = heardOf(x.accept);
    stale.frame.seq ^= 1;
    caller.control.heard(stale);
    caller.control.sent(Sent{x.request.end, caller.ready, true, x.request.end});
    CHECK(caller.control.state() == CallState::Calling && !caller.control.takeSetup());
    const auto full = nextFrame(caller, x.accept.end, peer.hash);
    CHECK(full && full->decoded && std::holds_alternative<wire::Connect>(full->frame.body));
    CHECK(full && full->frame.seq != x.request.frame.seq && !caller.control.acceptanceCode());
    CHECK((eventsOf(caller.control) == std::vector{CallEventKind::Calling}));
}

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
    // B answers A and hangs up before the answer's report: A's late report must connect B to no
    // one. The answer to A was on the air, so A gets its Disconnect. C, calling meanwhile, would be
    // answered late behind it: B takes C's call again once the air is free.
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
    (void)eventsOf(b.control);
    b.control.heard(heardOf(from_c));
    CHECK(b.control.state() == CallState::Idle);
    b.control.sent(Sent{from_c.end, from_c.end + kDeafAfter});  // A's answer's report
    CHECK(b.control.state() == CallState::Idle);
    CHECK(eventsOf(b.control).empty());
    const OnAir bye = b.transmit(from_c.end, a.hash).value_or(OnAir{});
    CHECK(bye.decoded && std::holds_alternative<wire::Disconnect>(bye.frame.body));
    CHECK(bye.frame.to == a.hash && !b.control.nextJob());
    Heard again = heardOf(from_c);
    again.start = bye.end + samplesFromMs(30'000);
    b.control.heard(again);
    CHECK(b.control.state() == CallState::Answered && b.control.peer() == c.hash);
    const OnAir to_c = b.transmit(again.start + again.samples, c.hash).value_or(OnAir{});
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
    // boundary).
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
    // Hang up on B and call C before any job is taken. B still gets its Disconnect (B's seq),
    // first; C's Connect follows.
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

// The lower takes the higher's call while its own Connect is on the air: the answer follows that
// Connect inside the wait of the higher, whichever comes first, the report or the decode.
ULTRA_TEST(theLowerAnswersInTimeThoughItsConnectIsReportedLate) {
    for (const bool reported_late : {false, true})
        for (const SampleTime slack : {kReplySlack, kMaxAnswerLateness}) {
            CallSettings calling = settingsFor("W1AW", 3);
            calling.attempts = 1;
            calling.reply_slack = slack;
            CallSettings answering = settingsFor("VE2ABC", 4);
            answering.reply_slack = slack;
            Station higher{CallControl(calling), wire::hashCallsign(calling.me)};
            Station lower{CallControl(answering), wire::hashCallsign(answering.me)};
            CHECK(higher.control.call(callsignOf("VE2ABC")));
            const OnAir from_higher = higher.transmit(0, lower.hash).value_or(OnAir{});
            CHECK(lower.control.call(callsignOf("W1AW")));
            const std::optional<tx::TxJob> ours = lower.control.takeJob();
            CHECK(ours.has_value());
            if (!ours) return;
            const OnAir on_air =
                airOf(*ours, from_higher.end + 7200,
                      wire::callPairKey(lower.hash, higher.hash, lower.control.keys().callee));
            const Sent report{on_air.end, on_air.end + kDeafAfter};
            if (!reported_late) lower.control.sent(report);
            lower.control.heard(heardOf(from_higher));
            if (reported_late) lower.control.sent(report);
            CHECK(lower.control.state() == CallState::Answered);
            higher.control.heard(heardOf(on_air));
            const OnAir ack = lower.transmit(on_air.end, higher.hash).value_or(OnAir{});
            CHECK(ack.decoded && ack.start <= on_air.end + kReplyGuard + slack);
            higher.control.advance(ack.start);
            higher.control.heard(heardOf(ack));
            CHECK(higher.control.state() == CallState::Connected);
            CHECK(lower.control.state() == CallState::Connected);
        }
}

}  // namespace ultra::session
