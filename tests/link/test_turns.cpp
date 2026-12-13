#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <utility>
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
constexpr RungCode kRung3{3};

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
    link::SenderTurns turns(arq, kA, kRung2, fixedWindow(3), 0);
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
    link::SenderTurns turns(arq, kA, kRung2, fixedWindow(1), 0);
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
    link::SenderTurns turns(arq, kA, kRung2, fixedWindow(2), 0);
    CHECK(turns.next(0).has_value());
    CHECK(!turns.next(1000000).has_value());
}

ULTRA_TEST(anUnusableWordClosesTheWindowAsAMiss) {
    // Codex on #123: a sealed word whose group the sender never sent, as its window's only event.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, fixedWindow(1), 0);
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
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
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
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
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
    // nothing decoded (a misread retry) is answered from the end its mark names and settles
    // nothing; the retries at the old mark are still answered and the command still repeated.
    link::RungCommander commander(kRung2, lengthOf);
    commander.want(kRung1);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung1));
    CHECK(commander.current() == kRung2 && commander.ackRung() == kRung1);
    for (int retry = 0; retry < 3; ++retry)
        CHECK(commander.burst(0, false, true) == lengthOf(kRung2));
    CHECK(commander.ackRung() == kRung1);
    // The change really applied, its first burst's members all lost: the end it names, unsettled.
    CHECK(commander.burst(0, true, false) == lengthOf(kRung1));
    // Then a member decodes at rung 1: settled.
    CHECK(commander.burst(0, true, true) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && commander.ackRung() == kNoRung);
}

ULTRA_TEST(theReceiversEndIsTheSendersOnAStep) {
    // Both ways, the receiver keys from the rung the mark names: the sender's own burst end,
    // whether the sender applied the command or missed it.
    for (const auto& [from, to] : {std::pair{kRung2, kRung1}, std::pair{kRung1, kRung2}}) {
        link::RungCommander commander(from, lengthOf);
        commander.want(to);
        CHECK(commander.burst(7000, false, false) == 7000 + lengthOf(from));  // missed it
        link::RungCommander applied(from, lengthOf);
        applied.want(to);
        CHECK(applied.burst(7000, true, true) == 7000 + lengthOf(to));
    }
}

ULTRA_TEST(anUpStepTheChannelCannotCarryIsCommandedBack) {
    // Mac on #123: the sender applied the up step and nothing decodes there. The receiver takes
    // the mark's word for the switch and commands the settled rung back, a new mark flip.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung2));
    CHECK(commander.current() == kRung2 && commander.mark() && commander.ackRung() == kRung1);
    commander.want(kRung3);  // never a third rung while one is outstanding
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, true, false) == lengthOf(kRung2));  // the command back, unheard
    CHECK(commander.ackRung() == kRung1);
    CHECK(commander.burst(0, false, true) == lengthOf(kRung1));  // the sender came back
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aMisreadUpStepHeals) {
    // A sender that never heard the up step keeps rung 1 and mark 0; one misread mark makes the
    // receiver take it for the switch and command rung 1 back. The sender's next burst (mark 0)
    // is then that command applied, and settles where both already are.
    link::RungCommander commander(kRung1, lengthOf);
    commander.want(kRung2);
    commander.burst(0, true, false);  // the misread
    CHECK(commander.burst(0, false, true) == lengthOf(kRung1));
    CHECK(commander.current() == kRung1 && !commander.mark() && commander.ackRung() == kNoRung);
}

ULTRA_TEST(aFadeAtTheStepDoesNotEndTheTransfer) {
    // Mac on #123: the sender sat at the up step's rung through a fade, 10 sends of its frame,
    // and then hears the command back. The old rung's sends do not count against the new one.
    ArqSender arq(1);
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
    for (int send = 0; send < link::kMaxSends; ++send) {
        const bool keyed = turns.next(0).has_value();
        CHECK(keyed);
        if (!keyed) return;
        turns.sent(lengthOf(kRung2));
        if (send + 1 < link::kMaxSends) turns.missed(kAckSamples);
    }
    ArqReceiver rx;  // nothing decoded: the word carries the command and no frame
    turns.acked(rx.ack(kRung1, wire::DriveAdvice::Hold), 3000000);
    const std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan.has_value() && !arq.failed());
    if (!plan) return;
    CHECK(plan->rung == kRung1 && plan->mark);
}

ULTRA_TEST(aFailedBurstsAckWaitsForItsRenderedEnd) {
    // Codex on #127: rx's last event of a failed rung 1 burst may carry a shorter shape's end
    // (rung 2's 303,360). The ACK keys from the chirp's start plus the rendered length of the rung
    // the mark names: 57,600 + 480 symbols of 1024 + the 1024-sample tail = 550,144, then the
    // sender's 500 ms of recovery and the guard.
    const link::BurstLength rendered = [](RungCode rung) {
        return rung == kRung1 ? SampleTime{550144} : SampleTime{57600 + 240 * 1024 + 1024};
    };
    link::RungCommander commander(kRung1, rendered);
    const std::optional<SampleTime> e = commander.burst(0, false, false);  // every member lost
    CHECK(e == 550144);
    if (!e) return;
    CHECK(link::replyNotBefore(*e, 24000) == 574624);
    // The sender's window opens at the same end, on its clock.
    CHECK(link::replyWindow(550144, 24000).earliest == 574144);
    CHECK(link::replyNotBefore(*e, 24000) >= link::replyWindow(550144, 24000).earliest);
}

ULTRA_TEST(aShrinkingCommandRefreshesFramesBeyondTheNewWindow) {
    // Codex on #123: three frames sent 9 times at rung 2 (W 3), then a command to rung 1 (W 1).
    // The frames outside the new window still had their sends: they get the fresh budget too.
    ArqSender arq(1);
    ArqReceiver rx;
    for (int n = 0; n < 3; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
    for (int send = 0; send < 9; ++send) {
        const bool keyed = turns.next(0).has_value();
        CHECK(keyed);
        if (!keyed) return;
        turns.sent(lengthOf(kRung2));
        if (send < 8) turns.missed(kAckSamples);
    }
    turns.acked(rx.ack(kRung1, wire::DriveAdvice::Hold), 3000000);  // nothing held, rung 1
    std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return;
    CHECK(plan->seqs.size() == 1 && plan->seqs[0] == 0);
    rx.receive(0, arq.payload(0));
    turns.sent(lengthOf(kRung1));
    turns.acked(rx.ack(kNoRung, wire::DriveAdvice::Hold), 4000000);
    for (int send = 0; send < 9; ++send) {  // frame 1 at rung 1: a whole budget left
        plan = turns.next(0);
        CHECK(plan.has_value() && !arq.failed());
        if (!plan) return;
        CHECK(plan->seqs[0] == 1);
        turns.sent(lengthOf(kRung1));
        turns.missed(kAckSamples);
    }
}

ULTRA_TEST(rungCommandsOnALongQueueStayCheap) {
    // Codex on #123: a whole file queued and the rung alternating every burst. A refresh that
    // walked the queue visited ~1.2e9 frames here; the sent span keeps it to W each.
    ArqSender arq(1);
    ArqReceiver rx;
    for (int n = 0; n < 70000; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung1, windowOf, 0);
    std::size_t delivered = 0;
    for (int burst = 0; burst < 100000 && !arq.done(); ++burst) {
        const std::optional<link::BurstPlan> plan = turns.next(0);
        if (!plan) break;
        for (const std::uint16_t seq : plan->seqs)
            rx.receive(seq, arq.payload(seq));
        turns.sent(lengthOf(plan->rung));
        turns.acked(rx.ack(plan->rung == kRung1 ? kRung2 : kRung1, wire::DriveAdvice::Hold), 0);
        delivered += rx.takeDelivered().size();
    }
    CHECK(arq.done() && !arq.failed());
    CHECK(delivered == 70000);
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
        link::SenderTurns turns(arq, kA, kRung2, windowOf, free_at);
        const std::optional<link::BurstPlan> plan = turns.next(ack_end + 4800);
        CHECK(plan.has_value());
        if (!plan) return;
        CHECK(plan->not_before == std::max(ack_end + 4800, free_at));
    }
    ArqSender arq(1);
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 1000);
    const std::optional<link::BurstPlan> late = turns.next(9000000);  // data queued long after
    CHECK(late.has_value() && late->not_before == 9000000);
}

ULTRA_TEST(anUnusableWordsCommandIsNotObeyed) {
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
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
