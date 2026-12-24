// The lower hash answers a crossed Connect only when it can keep the previous turn clear.

#include <algorithm>
#include <variant>

#include "call_harness.hpp"
#include "check.hpp"
#include "link/turn_timing.hpp"
#include "session/call_control.hpp"

namespace ultra::session {

using namespace harness;

// W1AW's hash twin answers the signature but cannot open frame 3 sealed to W1AW.
// Its closing Ident would overlap a late answer to W1AW's own Connect.
ULTRA_TEST(aCrossedAnswerLeavesTheShortCalleeItsIdent) {
    Station lower = shortStation("VE2ABC", 3);
    Station higher = stationOf("W1AW", 4);
    Station twin = shortStation("N15TJZU", 5);
    CHECK(lower.hash.value < higher.hash.value && twin.hash == higher.hash);
    CHECK(twin.control.keys().own != higher.control.keys().own);
    lower.control.takeCalls(Answering::Automatic);
    twin.control.takeCalls(Answering::Automatic);
    CHECK(lower.control.call(callsignOf("W1AW")));
    const auto brief = sendShortRequest(lower, twin);
    giveUp(twin, brief.request.end);
    const auto ident = twin.transmit(brief.request.end, wire::kEveryStation).value_or(OnAir{});
    CHECK(ident.decoded && std::holds_alternative<wire::Ident>(ident.frame.body));

    CHECK(higher.control.call(callsignOf("VE2ABC")));
    // As late as frame 4 could still come: the lower station has not given its short call up.
    const auto fourth = link::replyWindow(brief.request.end, kDeafAfter, kReplySlack);
    const auto crossing = higher.transmit(fourth.latest, lower.hash).value_or(OnAir{});
    CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
    CHECK(crossing.start >= lower.ready && crossing.end <= ident.start);
    const auto earliest = link::replyNotBefore(crossing.end, kDeafAfter);
    CHECK(earliest + kReplySlack + CallControl::longFrameSamples(Band::Wide) > ident.start);
    lower.control.advance(crossing.start);
    CHECK(lower.control.acceptanceCode() == kFrame4);
    lower.control.heard(heardOf(crossing));
    lower.control.advance(crossing.end);
    // Let any work still owed by the lower station go before delivering the retry.
    const auto sent = lower.transmit(crossing.end, higher.hash);
    CHECK(!sent || sent->start >= twin.ready + kReplyGuard);
    CHECK(!sent || !std::holds_alternative<wire::ConnectAck>(sent->frame.body));
    CHECK(!lower.control.takeSetup());

    const auto retry =
        nextFrame(higher, std::max(twin.ready, lower.ready) + kReplyGuard, lower.hash);
    CHECK(retry && retry->air == crossing.air);
    if (!retry) return;
    lower.control.heard(heardOf(*retry));
    const auto ack = lower.transmit(retry->end, higher.hash).value_or(OnAir{});
    const auto from = link::replyNotBefore(retry->end, kDeafAfter);
    CHECK(ack.decoded && std::holds_alternative<wire::ConnectAck>(ack.frame.body));
    CHECK(ack.start >= from && ack.start <= from + kReplySlack);
    higher.control.heard(heardOf(ack));
    CHECK(higher.control.state() == CallState::Connected);
    CHECK(lower.control.state() == CallState::Connected);
}

// The lower station keys its signature before the earlier Connect reaches control.
// Playout's report can only move the next key later, beyond that Connect's answer window.
ULTRA_TEST(anUnreportedSignatureCannotLeaveAnExpiredCrossedAnswer) {
    Station lower = shortStation("VE2ABC", 3);
    Station higher = stationOf("W1AW", 4);
    lower.control.takeCalls(Answering::Automatic);
    CHECK(higher.control.call(callsignOf("VE2ABC")));
    const auto crossing = higher.transmit(0, lower.hash).value_or(OnAir{});
    CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
    CHECK(lower.control.call(callsignOf("W1AW")));
    const auto job = lower.control.takeJob();
    CHECK(job);
    if (!job) return;
    const auto signature = airOf(*job, crossing.end, wire::publicKey());
    CHECK(signature.end > link::replyWindow(crossing.end, kDeafAfter, kReplySlack).latest);
    lower.control.heard(heardOf(crossing));
    lower.control.sent(Sent{signature.end, signature.end + kDeafAfter});
    lower.control.advance(signature.end);
    const auto next = lower.control.nextJob();
    CHECK(!next || next->kind != ControlJob::ConnectAck);
    CHECK(!lower.control.takeSetup());
}

ULTRA_TEST(aCrossedAnswerKeepsTheFullReplyAllowance) {
    for (const bool blocked : {false, true}) {
        Station lower = shortStation("VE2ABC", 3);
        Station higher = stationOf("W1AW", 4);
        CHECK(higher.control.call(callsignOf("VE2ABC")));
        const auto crossing = higher.transmit(0, lower.hash).value_or(OnAir{});
        CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
        CHECK(lower.control.call(callsignOf("W1AW"), 64));
        // The short signature is still queued. Only a previous turn can block the answer.
        const auto due = link::replyNotBefore(crossing.end, kDeafAfter);
        lower.control.holdJobsUntil(blocked ? due + 1 : due);
        lower.control.heard(heardOf(crossing));
        const auto job = lower.control.nextJob();
        CHECK(job && job->kind == (blocked ? ControlJob::Connect : ControlJob::ConnectAck));
        // Withheld, the lower's Connect waits past the higher's could-have-heard envelope.
        const SampleTime envelope = kReplyGuard + kReplySlack + link::kRoundTrip;
        CHECK(lower.control.nextJobAt() == (blocked ? crossing.end + envelope + kReplyGuard : due));
        const auto next = lower.transmit(crossing.end, higher.hash);
        CHECK(next && next->decoded);
        if (!next || !next->decoded) continue;
        if (blocked) {
            const auto* offer = std::get_if<wire::Connect>(&next->frame.body);
            CHECK(offer && offer->payload_bytes == 64);
            CHECK(!lower.control.takeSetup());
            // The higher takes it as a new call: it keys its Connect again at once, which the
            // lower, its turn now free, answers. No exchange is lost to a timeout.
            higher.control.heard(heardOf(*next));
            const auto again = higher.transmit(next->end, lower.hash);
            CHECK(again && std::holds_alternative<wire::Connect>(again->frame.body));
            CHECK(again && again->start <= link::replyNotBefore(next->end, kDeafAfter));
            if (!again) continue;
            lower.control.heard(heardOf(*again));
            const auto ack = lower.transmit(again->end, higher.hash);
            CHECK(ack && std::holds_alternative<wire::ConnectAck>(ack->frame.body));
            if (!ack) continue;
            higher.control.heard(heardOf(*ack));
            CHECK(higher.control.state() == CallState::Connected);
            CHECK(lower.control.state() == CallState::Connected);
        } else {
            higher.control.heard(heardOf(*next));
            CHECK(higher.control.state() == CallState::Connected);
            CHECK(lower.control.state() == CallState::Connected);
        }
    }
}

// Held past the higher's earliest retry, a withheld lower's Connect would cross that retry on the
// air: it keys nothing, and answers the retry once its turn is free.
ULTRA_TEST(aWithheldCallerYieldsToTheRetryItWouldCross) {
    Station lower = shortStation("VE2ABC", 3);
    Station higher = stationOf("W1AW", 4);
    CHECK(higher.control.call(callsignOf("VE2ABC")));
    const auto crossing = higher.transmit(0, lower.hash).value_or(OnAir{});
    CHECK(crossing.decoded && std::holds_alternative<wire::Connect>(crossing.frame.body));
    CHECK(lower.control.call(callsignOf("W1AW"), 64));
    const SampleTime deadline = link::replyWindow(crossing.end, kDeafAfter, kReplySlack).latest;
    const SampleTime retry_floor =
        link::replyNotBefore(deadline + CallControl::longFrameSamples(Band::Wide), kMaxDeafAfter);
    lower.control.holdJobsUntil(retry_floor - 1);  // a long earlier turn, ending before the retry
    lower.control.heard(heardOf(crossing));
    CHECK(!lower.control.nextJobAt());

    const auto retry = nextFrame(higher, crossing.end, lower.hash);
    CHECK(retry && std::holds_alternative<wire::Connect>(retry->frame.body));
    if (!retry) return;
    CHECK(retry->start >= retry_floor);
    lower.control.advance(retry->start);
    CHECK(!lower.control.nextJobAt());  // nothing on the air under the retry
    lower.control.heard(heardOf(*retry));
    const auto ack = lower.transmit(retry->end, higher.hash);
    CHECK(ack && std::holds_alternative<wire::ConnectAck>(ack->frame.body));
    if (!ack) return;
    higher.control.heard(heardOf(*ack));
    CHECK(higher.control.state() == CallState::Connected);
    CHECK(lower.control.state() == CallState::Connected);
}
}  // namespace ultra::session
