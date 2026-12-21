// The sender's own step-down (docs/design/link.md, Timeouts and failure): two windows in a row
// with no usable answer move it one rung down, flip its mark and restart its sends. And Codex's
// traces on #137 end to end: a commander that misnames the sender's rung never reaches it, and
// the step-down is what ends that.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/file_stream.hpp"
#include "link/link_fixture.hpp"
#include "link/rung_command.hpp"
#include "link/turns.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqReceiver;
using link::ArqSender;

ULTRA_TEST(twoUnheardWindowsStepTheSenderDown) {
    ArqSender arq(1);
    for (int n = 0; n < 8; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, {kRung3}, windowOf, 0);
    std::optional<link::BurstPlan> plan = unheardTurn(turns);
    CHECK(plan && plan->rung == kRung3 && !plan->mark && plan->seqs.size() == 6);
    plan = unheardTurn(turns);  // the second in a row
    CHECK(plan && plan->rung == kRung3);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == kRung2 && plan->mark && plan->seqs.size() == 3);
    unheardTurn(turns);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == kRung1 && !plan->mark && plan->seqs.size() == 1);
    for (int n = 0; n < 4; ++n) {  // the slowest rung is the floor
        plan = unheardTurn(turns);
        CHECK(plan && plan->rung == kRung1 && !plan->mark);
    }
}

// An OFDM sender steps down on its own too: two unheard windows move it one rung down, its
// unacknowledged bytes re-cut at the new rung's capacity in a new epoch; its mark stays between
// OFDM rungs (the descriptor names the rung). A call has no type: from the lowest OFDM rung the
// step crosses to rung 3, flipping the mark, and goes on down to rung 1, the floor.
ULTRA_TEST(anOfdmSenderStepsDownByRecutting) {
    ArqSender arq(13);
    queueFile(arq, RungCode{6});
    link::SenderTurns turns(arq, kA, {RungCode{6}, &capacityOf}, fixedWindow(13), 0);
    std::optional<link::BurstPlan> plan = unheardTurn(turns);
    CHECK(plan && plan->rung == RungCode{6} && !plan->mark);
    CHECK(arq.epoch() == 0);
    (void)unheardTurn(turns);  // the second miss steps down and re-cuts
    CHECK(arq.epoch() == 1);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == RungCode{5} && !plan->mark && plan->seqs.size() == 13);
    CHECK(arq.epoch() == 1 && arq.origin() == 13);
    if (plan)
        for (const std::uint16_t seq : plan->seqs)
            CHECK(arq.piece(seq).bytes.size() == capacityOf(RungCode{5}));
    (void)unheardTurn(turns);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == RungCode{4} && !plan->mark);
    CHECK(arq.epoch() == 2);
    (void)unheardTurn(turns);
    plan = unheardTurn(turns);  // the crossing down: a robust rung's block, the mark flipped
    CHECK(plan && plan->rung == kRung3 && plan->mark);
    CHECK(arq.epoch() == 3);
    if (plan)
        for (const std::uint16_t seq : plan->seqs)
            CHECK(arq.piece(seq).bytes.size() == capacityOf(kRung3));
    (void)unheardTurn(turns);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == kRung2 && !plan->mark);
    (void)unheardTurn(turns);
    plan = unheardTurn(turns);
    CHECK(plan && plan->rung == kRung1 && plan->mark);
    for (int n = 0; n < 4; ++n) {  // the floor
        plan = unheardTurn(turns);
        CHECK(plan && plan->rung == kRung1);
    }
}

// A step-down whose re-cut is refused (four epochs open, none confirmed) keeps the rung: the
// sender resends at it until an ACK confirms.
ULTRA_TEST(aRefusedRecutKeepsTheRung) {
    ArqSender arq(13);
    queueFile(arq, RungCode{8});
    link::SenderTurns turns(arq, kA, {RungCode{8}, &capacityOf}, fixedWindow(13), 0);
    std::optional<link::BurstPlan> plan;
    for (int n = 0; n < 8; ++n)
        plan = unheardTurn(turns);
    CHECK(plan && plan->rung == RungCode{5} && arq.openEpochs() == link::kMaxOpenEpochs);
    for (int n = 0; n < 4; ++n) {
        plan = unheardTurn(turns);
        CHECK(plan && plan->rung == RungCode{5});
    }
    CHECK(arq.epoch() == 3);
}

ULTRA_TEST(aHeardWordBetweenMissesKeepsTheRung) {
    // One lost ACK is ARQ's: a usable word (even one that carries nothing) restarts the count. An
    // unusable word counts as unheard.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, {kRung2}, windowOf, 0);
    for (int n = 0; n < 3; ++n) {
        unheardTurn(turns);
        const std::optional<link::BurstPlan> plan = turns.next(0);
        CHECK(plan && plan->rung == kRung2);
        if (!plan) return;
        turns.sent(lengthOf(kRung2));
        turns.acked(rx.ack(kNoRung, wire::DriveAdvice::Hold), 0);
    }
    unheardTurn(turns);
    std::optional<link::BurstPlan> plan = turns.next(0);
    CHECK(plan && plan->rung == kRung2);
    if (!plan) return;
    turns.sent(lengthOf(kRung2));
    wire::AckWord impossible = rx.ack(kNoRung, wire::DriveAdvice::Hold);
    impossible.group = 5;
    turns.acked(impossible, 0);
    plan = turns.next(0);
    CHECK(plan && plan->rung == kRung1 && plan->mark);
}

// Every burst is answered and brings one new frame, never the oldest: no two unheard turns, so
// the oldest frame's sends run out at rung 4. The sender then crosses to rung 3 by itself, and
// the transfer fails only once they run out at rung 1 too.
ULTRA_TEST(spentSendsStepTheSenderDownThoughEveryBurstIsAnswered) {
    constexpr RungCode kRung4{4};
    ArqSender arq(13);
    queueFile(arq, kRung4);
    link::SenderTurns turns(arq, kA, {kRung4, &capacityOf}, fixedWindow(13), 0);
    const auto answered = [&](std::uint32_t mask) {
        const std::optional<link::BurstPlan> plan = turns.next(0);
        if (!plan) return kNoRung;
        turns.sent(lengthOf(plan->rung));
        const wire::AckWord word{.type = wire::AckType::Ack,
                                 .group = 0,
                                 .frame_mask = static_cast<std::uint16_t>(mask),
                                 .rung = kNoRung,
                                 .drive = wire::DriveAdvice::Hold,
                                 .move_epoch = 0,
                                 .anchor_optional = true,
                                 .next_short = true};
        CHECK(turns.acked(word, 0) && turns.lastFate() == link::AckFate::Applied);
        return plan->rung;
    };
    for (int n = 1; n <= kMaxSends; ++n)
        CHECK(answered((2U << n) - 2U) == kRung4);
    CHECK(!arq.failed() && turns.rung() == kRung3 && turns.mark());
    const std::optional<link::RungMove> move = turns.takeMove();
    CHECK(move && move->accepted && move->requested == kRung3 &&
          move->cause == link::MoveCause::SendsSpent);
    // The answer spoke for the rung it left.
    const std::optional<link::BurstPlan> crossed = turns.next(0);
    CHECK(crossed && !crossed->anchor_optional && !crossed->short_chirp);
}

// With four epochs open no re-cut is accepted. Each word's command is refused; the one that spends
// the sends is followed by the sender's own step, refused too, and that is the move on record.
ULTRA_TEST(aRefusedCommandGivesWayToTheSpentSendsStep) {
    ArqSender arq(13);
    ArqReceiver rx;
    queueFile(arq, RungCode{8});
    link::SenderTurns turns(arq, kA, {RungCode{8}, &capacityOf}, fixedWindow(13), 0);
    for (int n = 0; n < 6; ++n)
        (void)unheardTurn(turns);
    CHECK(turns.rung() == RungCode{5} && arq.openEpochs() == link::kMaxOpenEpochs);
    for (int n = 1; n <= kMaxSends; ++n) {
        CHECK(turns.next(0).has_value());
        turns.sent(lengthOf(turns.rung()));
        CHECK(turns.acked(rx.ack(RungCode{8}, wire::DriveAdvice::Hold), 0));
        const std::optional<link::RungMove> move = turns.takeMove();
        const bool spent = n == kMaxSends;
        CHECK(move && !move->accepted && move->rung == RungCode{5});
        CHECK(move && move->requested == RungCode{static_cast<std::uint8_t>(spent ? 4 : 8)});
        CHECK(move &&
              move->cause == (spent ? link::MoveCause::SendsSpent : link::MoveCause::Command));
    }
    CHECK(!turns.next(0) && arq.failed());
}

ULTRA_TEST(spentSendsFailTheTransferOnlyAtTheSlowestRung) {
    ArqSender arq(3);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, {kRung2}, windowOf, 0);
    const auto empty_answers = [&](RungCode rung) {
        for (int n = 0; n < kMaxSends; ++n) {
            const std::optional<link::BurstPlan> plan = turns.next(0);
            CHECK(plan && plan->rung == rung);
            if (!plan) return;
            turns.sent(lengthOf(rung));
            CHECK(turns.acked(rx.ack(kNoRung, wire::DriveAdvice::Hold), 0));
        }
    };
    empty_answers(kRung2);
    empty_answers(kRung1);
    CHECK(turns.rung() == kRung1 && !arq.failed());
    CHECK(!turns.next(0) && arq.failed());
}

ULTRA_TEST(aStepDownRestartsTheSends) {
    // Eight sends heard at rung 2, then two unheard: the frame's sends at rung 2 say nothing about
    // rung 1, so it gets a fresh budget there instead of failing on its 11th send.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, {kRung2}, windowOf, 0);
    for (int send = 0; send < 8; ++send) {
        CHECK(turns.next(0).has_value());
        turns.sent(lengthOf(kRung2));
        turns.acked(rx.ack(kNoRung, wire::DriveAdvice::Hold), 0);
    }
    unheardTurn(turns);
    unheardTurn(turns);
    for (int send = 0; send < link::kMaxSends - 1; ++send) {
        const std::optional<link::BurstPlan> plan = unheardTurn(turns);
        CHECK(plan && plan->rung == kRung1 && !arq.failed());
    }
}

namespace {

// Two stations on one clock: A's turns and arq, B's commander and arq. A burst's members decode
// at B only if its rung is at most `carries` (a channel that carries a rung carries every slower
// one; kNoRung: none); its mark is read inverted if `misread`. B keys its ACK from the end its
// commander names, `lateness` past its not_before (inside the answer envelope); A takes it if it
// starts inside A's window from A's true end, which an end two rungs apart can (Codex on #137),
// and not if `lost`.
struct Call {
    ArqSender arq{1};
    ArqReceiver rx;
    link::SenderTurns turns;
    link::RungCommander commander;
    SampleTime now = 0;
    SampleTime lateness = 0;
    bool heard = false;  // the last turn's ACK reached A inside its window

    Call(RungCode first, int frames)
        : turns(arq, kA, {first}, windowOf, 0), commander(first, lengthOf) {
        for (int n = 0; n < frames; ++n)
            arq.push(payloadOf(n));
    }

    // The plan A keyed, for the test to check.
    std::optional<link::BurstPlan> turn(RungCode carries, bool misread, bool lost, RungCode wish) {
        const std::optional<link::BurstPlan> plan = turns.next(now);
        if (!plan) return plan;
        const SampleTime end = plan->not_before + lengthOf(plan->rung);
        const link::ReplyWindow window = turns.sent(end);
        const std::optional<RungCode> decoded =
            plan->rung.value <= carries.value ? std::optional{plan->rung} : kNothing;
        const std::optional<SampleTime> e =
            commander.burst(plan->not_before, plan->mark != misread, decoded);
        if (decoded)
            for (const std::uint16_t seq : plan->seqs)
                rx.receive(seq, arq.piece(seq));
        commander.want(wish);
        now = window.latest + 2 * kAckSamples;
        heard = false;
        if (!e || lost) {
            turns.missed(kAckSamples);
            return plan;
        }
        const link::AckPlan ack =
            link::planAck(rx, *e, kB, commander.ackRung(), wire::DriveAdvice::Hold);
        const SampleTime start = ack.not_before + lateness;
        heard = start >= window.earliest && start <= window.latest;
        if (heard)
            turns.acked(ack.word, start + kAckSamples);
        else
            turns.missed(kAckSamples);  // outside A's window: never decoded there
        return plan;
    }

    // Fault-free turns on a channel that carries rungs up to `carries`, rate wishing for it,
    // until the transfer ends.
    void runOut(RungCode carries) {
        for (int n = 0; n < 60 && !arq.done() && !arq.failed(); ++n)
            turn(carries, false, false, carries);
    }

    bool deliveredInOrder(int frames) {
        const std::vector<link::StreamPiece> delivered = rx.takeDelivered();
        bool in_order = static_cast<int>(delivered.size()) == frames;
        for (std::size_t n = 0; in_order && n < delivered.size(); ++n)
            in_order = delivered[n] == payloadOf(static_cast<int>(n));
        return arq.done() && !arq.failed() && in_order;
    }
};

}  // namespace

ULTRA_TEST(aMisreadUnderADecodeThenADeadUpStepRecovers) {
    // Codex on #137: a decode at 1 under a misread mark inverts B's parity; B commands 2, which A
    // obeys; 2 is dead, and A's correctly read mark equals B's stored one, so B keys every ACK
    // from 1's end, far outside A's window. Two unheard windows step A down to 1, where its
    // decode resynchronises B.
    Call call(kRung1, 6);
    call.turn(kRung1, true, false, kRung2);
    CHECK(call.commander.current() == kRung1 && call.commander.mark());  // inverted
    const std::optional<link::BurstPlan> up = call.turn(kRung1, false, false, kRung1);
    CHECK(up && up->rung == kRung2 && up->mark);
    call.runOut(kRung1);
    CHECK(call.deliveredInOrder(6));
}

ULTRA_TEST(aSenderTwoChangesAwayRecovers) {
    // Codex on #137: A at 3, B's command to 2 lost, then two failed bursts at 3 read with the
    // wrong mark, on a channel that carries only rung 1. Whatever B makes of them, A's step-down
    // and its first decoded member at 1 end it.
    Call call(kRung3, 6);
    const std::optional<link::BurstPlan> first = call.turn(kRung1, false, true, kRung2);
    const std::optional<link::BurstPlan> second = call.turn(kRung1, true, false, kRung1);
    CHECK(first && second && first->rung == kRung3 && second->rung == kRung3 && !second->mark);
    CHECK(!call.heard);  // B adopted 2 on the misread: keyed from 2's end, 5,664 samples early
    // Two windows unheard: A is already at 2 for the third burst.
    const std::optional<link::BurstPlan> third = call.turn(kRung1, true, false, kRung1);
    CHECK(third && third->rung == kRung2 && third->mark);
    call.runOut(kRung1);
    CHECK(call.deliveredInOrder(6));
}

ULTRA_TEST(anInvertedParityOnOneRungStillStepsDown) {
    // Codex on #137: both at 2; a decode at 2 under a misread mark; then 2 stops carrying and
    // only 1 works. B's ACKs, correctly timed, used to recall A to 2, its own rung, and A heard
    // usable words for ever. Now B adopts 2 at A's mark and commands 1.
    Call call(kRung2, 9);
    call.turn(kRung2, true, false, kNoRung);
    call.runOut(kRung1);
    CHECK(call.deliveredInOrder(9));
}

ULTRA_TEST(aCommandForTheSendersOwnRungIsUnheard) {
    // Codex on #137: both at 2; a decode at 2 under a misread mark; B commands 3, A obeys (3/1,
    // B's stored mark). 3 does not carry. B keys from 2's end: from 5,664 samples of answer
    // lateness its ACK, repeating 3, lands inside A's window from 3's end. Usable words for ever,
    // none of them progress: as unheard, two of them step A down to 2. Below 5,664 the same
    // words miss the window; both ways A steps down.
    for (const SampleTime lateness : {SampleTime{5663}, SampleTime{5664}, SampleTime{7200}}) {
        Call call(kRung2, 12);
        call.lateness = lateness;
        call.turn(kRung2, true, false, kRung3);
        CHECK(call.commander.ackRung() == kRung3);
        const std::optional<link::BurstPlan> up = call.turn(kRung2, false, false, kRung2);
        CHECK(up && up->rung == kRung3 && up->mark);
        CHECK(call.heard == (lateness >= 5664));
        call.runOut(kRung2);
        CHECK(call.deliveredInOrder(12));
    }
}

ULTRA_TEST(aStaleCommandCanStepAWorkingLinkDown) {
    // Codex on #137: a word commanding the sender's own rung shows the two ends disagree, not
    // that the sender flipped. Both at 2: B decodes and asks for 3, the ACK is lost; A's next
    // burst at 2 is undecoded and its mark misread, so B takes it for an uncarried up step and
    // commands 2 back, from 3's end, which lands in 2's window (up to 79,680 samples late). The
    // cumulative word still retires the three frames delivered; as the second unheard window it
    // steps A to 1, where a decode brings B back: one rung lost, rate's to win back.
    for (const SampleTime lateness : {SampleTime{0}, SampleTime{79680}, SampleTime{79681}}) {
        Call call(kRung2, 9);
        call.lateness = lateness;
        const std::optional<link::BurstPlan> first = call.turn(kRung2, false, true, kRung3);
        const std::optional<link::BurstPlan> second = call.turn(kRung1, true, false, kNoRung);
        CHECK(first && second && first->rung == kRung2 && !first->mark);
        CHECK(second && second->rung == kRung2 && !second->mark);
        CHECK(call.commander.current() == kRung3 && call.commander.ackRung() == kRung2);
        const bool heard = call.heard;
        CHECK(heard == (lateness <= 79680));
        const std::optional<link::BurstPlan> third = call.turn(kRung1, false, false, kRung1);
        CHECK(third && third->rung == kRung1 && third->mark);
        CHECK(third && third->seqs.front() == (heard ? 3 : 0));  // retired only by a word heard
        call.runOut(kRung1);
        CHECK(call.deliveredInOrder(9));
    }
}
