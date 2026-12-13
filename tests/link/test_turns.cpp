#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/rung_command.hpp"
#include "link/turns.hpp"

using namespace ultra;
using link::ArqReceiver;
using link::ArqSender;

namespace {

// Both stations on one clock (the air's), deaf-afters announced: A sends, B acknowledges.
constexpr link::PeerTiming kA{.my_deaf_after = 4800, .peer_deaf_after = 9600};
constexpr link::PeerTiming kB{.my_deaf_after = 9600, .peer_deaf_after = 4800};
constexpr SampleTime kSlot = 245760;       // one member (a 5.12 s frame)
constexpr SampleTime kChirp = 57600;       // the burst's chirp
constexpr SampleTime kAckSamples = 99840;  // a fixture: the rendered ACK's length is tx's

std::vector<std::uint8_t> payloadOf(int n) {
    return {static_cast<std::uint8_t>(n)};
}

constexpr RungCode kRung1{1};
constexpr RungCode kRung2{2};

link::WindowRule fixedWindow(std::size_t w) {
    return [w](RungCode) { return w; };
}

// Rung 1's bursts hold one slot, rung 2's three (the 19 s rule on the 16-FSK shapes).
std::size_t windowOf(RungCode rung) {
    return rung == kRung1 ? 1 : 3;
}

// A burst's air length: its chirp, its slots (one 10.24 s rung 1 slot, or three 5.12 s rung 2
// slots) and peak control's 1024-sample tail.
SampleTime lengthOf(RungCode rung) {
    return rung == kRung1 ? kChirp + 2 * kSlot + 1024 : kChirp + 3 * kSlot + 1024;
}

}  // namespace

ULTRA_TEST(aTransferAlternatesBurstsAndAcksInTheirWindows) {
    ArqSender arq(3);
    ArqReceiver rx;
    for (int n = 0; n < 7; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, {fixedWindow(3), lengthOf}, 0);
    SampleTime now = 0;
    std::optional<SampleTime> last_ack_end;
    int bursts = 0;
    while (const std::optional<link::BurstPlan> plan = turns.next(now)) {
        CHECK(plan->seqs.size() == 3);
        if (last_ack_end)  // B hears the burst: its deaf-after and the guard past its ACK
            CHECK(plan->not_before == *last_ack_end + kB.my_deaf_after + wire::kReplyGuard);
        CHECK(!turns.next(plan->not_before));  // one burst at a time: it awaits its answer
        const SampleTime end = plan->not_before + kChirp + 3 * kSlot;
        const link::ReplyWindow window = turns.sent(end);
        for (const std::uint16_t seq : plan->seqs)
            rx.receive(seq, arq.payload(seq));
        const link::AckPlan ack = link::planAck(rx, end, kB, kNoRung, wire::DriveAdvice::Hold);
        CHECK(ack.not_before >= window.earliest && ack.not_before <= window.latest);
        CHECK(ack.not_before >= end + kA.my_deaf_after);  // A hears it
        last_ack_end = ack.not_before + kAckSamples;
        turns.acked(ack.word, *last_ack_end);
        now = *last_ack_end;
        ++bursts;
    }
    CHECK(bursts == 3 && arq.done());
    CHECK(rx.takeDelivered().size() == 7);
}

ULTRA_TEST(aRetryAfterAMissingAckWaitsOutTheLatestAck) {
    ArqSender arq(1);
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, {fixedWindow(1), lengthOf}, 0);
    const std::optional<link::BurstPlan> first = turns.next(0);
    CHECK(first.has_value());
    if (!first) return;
    const link::ReplyWindow window = turns.sent(first->not_before + kChirp + kSlot);
    turns.missed(kAckSamples);
    // Decided early (a fast host): the retry still waits for an ACK sent at the latest start to
    // end, and for its sender's deaf-after and the guard.
    const std::optional<link::BurstPlan> retry = turns.next(window.latest);
    CHECK(retry.has_value());
    if (!retry) return;
    CHECK(retry->seqs == first->seqs);
    CHECK(retry->not_before == window.latest + kAckSamples + kB.my_deaf_after + wire::kReplyGuard);
    CHECK(arq.missedAcks() == 1);
}

ULTRA_TEST(aBurstAwaitingItsAnswerHoldsTheNext) {
    ArqSender arq(2);
    for (int n = 0; n < 4; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, {fixedWindow(2), lengthOf}, 0);
    CHECK(turns.next(0).has_value());
    CHECK(!turns.next(1000000).has_value());
}

ULTRA_TEST(anUnusableWordClosesTheWindowAsAMiss) {
    // Codex on #123: a sealed word whose group the sender never sent, as its window's only event.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, {fixedWindow(1), lengthOf}, 0);
    for (int window = 1; window <= 2; ++window) {
        const std::optional<link::BurstPlan> plan = turns.next(0);
        CHECK(plan.has_value());
        if (!plan) return;
        CHECK(arq.nextBurst().empty());  // polled while it waits: no send charged
        const SampleTime end = plan->not_before + kChirp + kSlot;
        turns.sent(end);
        wire::AckWord impossible = rx.ack(kNoRung, wire::DriveAdvice::Hold);
        impossible.group = 2;
        turns.acked(impossible, end + 100000);
        CHECK(arq.base() == 0 && arq.missedAcks() == window && !arq.awaitingAck());
        turns.acked(impossible, end + 100000);  // a duplicate: no window, no second miss
        CHECK(arq.missedAcks() == window);
    }
    const std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    rx.receive(0, arq.payload(0));
    turns.sent(plan->not_before + kChirp + kSlot);
    turns.acked(rx.ack(kNoRung, wire::DriveAdvice::Hold), plan->not_before + 2000000);
    CHECK(arq.done() && arq.missedAcks() == 0);
}

ULTRA_TEST(aCommandedRungMovesTheNextBurstAndFlipsItsMark) {
    ArqSender arq(1);
    ArqReceiver rx;
    for (int n = 0; n < 6; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, 0);
    link::RungCommander commander(kRung2, lengthOf);
    std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->rung == kRung2 && !plan->mark && plan->seqs.size() == 3);
    CHECK(commander.burst(0, plan->mark, true) == lengthOf(kRung2));
    for (const std::uint16_t seq : plan->seqs)
        rx.receive(seq, arq.payload(seq));
    commander.want(kRung1);  // rate drops a rung
    turns.sent(lengthOf(kRung2));
    turns.acked(rx.ack(commander.ackRung(), wire::DriveAdvice::Hold), 1100000);
    plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->rung == kRung1 && plan->mark && plan->seqs.size() == 1);
    // A member decoded at the rung the flipped mark names: the command is settled.
    CHECK(commander.burst(2000000, plan->mark, true) == 2000000 + lengthOf(kRung1));
    CHECK(commander.ackRung() == kNoRung && commander.current() == kRung1);
}

ULTRA_TEST(aLostCommandKeepsTheRungAndIsRepeated) {
    ArqSender arq(1);
    for (int n = 0; n < 6; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, 0);
    link::RungCommander commander(kRung2, lengthOf);
    std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return;
    commander.burst(0, plan->mark, true);
    commander.want(kRung1);
    turns.sent(lengthOf(kRung2));
    turns.missed(kAckSamples);  // the ACK carrying the command is lost
    plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->rung == kRung2 && !plan->mark);  // the sender never changes rung on its own
    CHECK(commander.burst(0, plan->mark, true) == lengthOf(kRung2));
    CHECK(commander.ackRung() == kRung1);  // still outstanding: the next ACK repeats it
    commander.want(kRung2);                // a second wish waits for the first to settle
    CHECK(commander.ackRung() == kRung1);
}

ULTRA_TEST(oneMisreadMarkNeverStrandsTheOldRung) {
    // Codex on #123: while a command is outstanding both marks are legal. A flipped mark with
    // nothing decoded (a misread retry, a foreign chirp) answers from the later end and settles
    // nothing; the retries at the old mark are still answered and the command still repeated.
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    const SampleTime later = std::max(lengthOf(kRung1), lengthOf(kRung2));
    CHECK(commander.burst(0, true, false) == later);
    CHECK(commander.current() == kRung2 && commander.ackRung() == kRung1);
    for (int retry = 0; retry < 3; ++retry)
        CHECK(commander.burst(0, false, true) == lengthOf(kRung2));
    CHECK(commander.ackRung() == kRung1);
    // The change really applied, its first burst's members all lost: still unproven, the later end.
    CHECK(commander.burst(0, true, false) == later);
    // Then a member decodes at rung 1: settled.
    CHECK(commander.burst(0, true, true) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
}

ULTRA_TEST(anUnprovenUpStepIsNotAnswered) {
    // Mac on #123: the later end is the commanded rung's, and a sender that missed the command
    // sent the shorter burst and is retrying by then; answering there would key into its retry.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    CHECK(!commander.burst(0, false, false).has_value());
    CHECK(!commander.burst(0, true, false).has_value());
    CHECK(commander.burst(0, false, true) == lengthOf(kRung1));  // missed: the old rung, proven
    CHECK(commander.burst(0, true, true) == lengthOf(kRung2));   // applied and decoded: settled
    CHECK(commander.current() == kRung2 && commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aSwitchedSenderHearsTheUnprovenDownStepsAck) {
    // The sender applied rung 2 -> 1; the receiver decoded nothing of its first rung 1 burst and
    // answers from rung 2's later end: the sender's window reaches it until the switch is
    // confirmed.
    ArqSender arq(1);
    ArqReceiver rx;
    for (int n = 0; n < 6; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, 0);
    link::RungCommander commander(kRung2, lengthOf);
    std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return;
    for (const std::uint16_t seq : plan->seqs)
        rx.receive(seq, arq.payload(seq));
    commander.burst(0, plan->mark, true);
    commander.want(kRung1);
    turns.sent(lengthOf(kRung2));
    turns.acked(rx.ack(commander.ackRung(), wire::DriveAdvice::Hold), 1100000);
    plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->rung == kRung1 && plan->mark);
    const SampleTime start = 2000000;
    const link::ReplyWindow window = turns.sent(start + lengthOf(kRung1));
    const std::optional<SampleTime> e = commander.burst(start, plan->mark, false);
    CHECK(e == start + lengthOf(kRung2));
    if (!e) return;
    const SampleTime ack = link::replyNotBefore(*e, kA.my_deaf_after);
    CHECK(ack >= window.earliest && ack + wire::kMaxAnswerLateness <= window.latest);
    // The receiver still repeats the command; a later word without it confirms the switch.
    turns.acked(rx.ack(commander.ackRung(), wire::DriveAdvice::Hold), ack + kAckSamples);
    plan = turns.next(0);
    if (!plan) return;
    CHECK(turns.sent(3000000 + lengthOf(kRung1)).latest > 3000000 + lengthOf(kRung1) + 100000);
    commander.burst(3000000, plan->mark, true);
    turns.acked(rx.ack(commander.ackRung(), wire::DriveAdvice::Hold), 4000000);
    plan = turns.next(0);
    if (!plan) return;
    const link::ReplyWindow settled = turns.sent(5000000 + lengthOf(kRung1));
    CHECK(settled.latest == link::replyWindow(5000000 + lengthOf(kRung1), kA.my_deaf_after).latest);
}

ULTRA_TEST(anUnexpectedMarkIsNotAnswered) {
    link::RungCommander commander(kRung2, lengthOf);
    CHECK(!commander.burst(0, true, false).has_value());  // no command outstanding
    CHECK(!commander.burst(0, true, true).has_value());
    CHECK(commander.burst(0, false, false) == lengthOf(kRung2));
}

ULTRA_TEST(theFirstBurstWaitsForThePeerToHearAgain) {
    // Codex on #123: Connected arrives as the ConnectAck ends, while its sender is still deaf.
    for (const SampleTime deaf : {SampleTime{0}, SampleTime{24000}, SampleTime{122400}}) {
        ArqSender arq(1);
        arq.push(payloadOf(0));
        const SampleTime ack_end = 5000000;
        const SampleTime free_at = ack_end + deaf + wire::kReplyGuard;  // session's peerFreeAt
        link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, free_at);
        const std::optional<link::BurstPlan> plan = turns.next(ack_end + 4800);
        CHECK(plan.has_value());
        if (!plan) return;
        CHECK(plan->not_before == std::max(ack_end + 4800, free_at));
    }
    ArqSender arq(1);
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, 1000);
    const std::optional<link::BurstPlan> late = turns.next(9000000);  // data queued long after
    CHECK(late.has_value() && late->not_before == 9000000);
}

ULTRA_TEST(anUnusableWordsCommandIsNotObeyed) {
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, {windowOf, lengthOf}, 0);
    std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return;
    turns.sent(1000000);
    wire::AckWord word = rx.ack(kRung1, wire::DriveAdvice::Hold);
    word.group = 5;  // impossible for this sender
    turns.acked(word, 1100000);
    plan = turns.next(0);
    CHECK(plan.has_value());
    if (!plan) return;
    CHECK(plan->rung == kRung2 && !plan->mark);
}
