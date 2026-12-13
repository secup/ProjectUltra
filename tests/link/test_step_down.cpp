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
#include "link/link_fixture.hpp"
#include "link/rung_command.hpp"
#include "link/turns.hpp"

using namespace ultra;
using namespace link_fixture;
using link::ArqReceiver;
using link::ArqSender;

namespace {

// One burst of `turns`, sent at its plan and missed: no usable word in its window.
std::optional<link::BurstPlan> unheardTurn(link::SenderTurns& turns) {
    std::optional<link::BurstPlan> plan = turns.next(0);
    if (!plan) return plan;
    turns.sent(plan->not_before + lengthOf(plan->rung));
    turns.missed(kAckSamples);
    return plan;
}

}  // namespace

ULTRA_TEST(twoUnheardWindowsStepTheSenderDown) {
    ArqSender arq(1);
    for (int n = 0; n < 8; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA, kRung3, windowOf, 0);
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

ULTRA_TEST(aHeardWordBetweenMissesKeepsTheRung) {
    // One lost ACK is ARQ's: a usable word (even one that carries nothing) restarts the count. An
    // unusable word counts as unheard.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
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

ULTRA_TEST(aStepDownRestartsTheSends) {
    // Eight sends heard at rung 2, then two unheard: the frame's sends at rung 2 say nothing about
    // rung 1, so it gets a fresh budget there instead of failing on its 11th send.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA, kRung2, windowOf, 0);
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
// one; kNoRung: none); its mark is read inverted if `misread`; its ACK reaches A only at the
// window B's commander keys from A's true end, and not if `lost`.
struct Call {
    ArqSender arq{1};
    ArqReceiver rx;
    link::SenderTurns turns;
    link::RungCommander commander;
    SampleTime now = 0;

    Call(RungCode first, int frames)
        : turns(arq, kA, first, windowOf, 0), commander(first, lengthOf) {
        for (int n = 0; n < frames; ++n)
            arq.push(payloadOf(n));
    }

    void turn(RungCode carries, bool misread, bool lost, RungCode wish) {
        const std::optional<link::BurstPlan> plan = turns.next(now);
        if (!plan) return;
        const SampleTime end = plan->not_before + lengthOf(plan->rung);
        turns.sent(end);
        const std::optional<RungCode> decoded =
            plan->rung.value <= carries.value ? std::optional{plan->rung} : kNothing;
        const std::optional<SampleTime> e =
            commander.burst(plan->not_before, plan->mark != misread, decoded);
        if (decoded)
            for (const std::uint16_t seq : plan->seqs)
                rx.receive(seq, arq.payload(seq));
        commander.want(wish);
        now = end + 2 * kAckSamples;
        if (!e || *e != end || lost) {
            turns.missed(kAckSamples);  // keyed from another end: outside A's window
            return;
        }
        const link::AckPlan ack =
            link::planAck(rx, *e, kB, commander.ackRung(), wire::DriveAdvice::Hold);
        turns.acked(ack.word, ack.not_before + kAckSamples);
    }

    // Fault-free turns at a channel that carries only rung 1, until the transfer ends.
    void runOutAtRung1() {
        for (int n = 0; n < 40 && !arq.done() && !arq.failed(); ++n)
            turn(kRung1, false, false, kRung1);
    }
};

}  // namespace

ULTRA_TEST(aMisreadUnderADecodeThenADeadUpStepRecovers) {
    // Codex on #137, P1 1: a decode at 1 under a misread mark inverts B's parity; B commands 2,
    // which A obeys; 2 is dead, and A's correctly read mark equals B's stored one, so B keys every
    // ACK from 1's end. Two unheard windows step A down to 1, where its decode resynchronises B.
    Call call(kRung1, 6);
    call.turn(kRung1, true, false, kRung2);
    CHECK(call.commander.current() == kRung1 && call.commander.mark());  // inverted
    call.runOutAtRung1();
    CHECK(call.arq.done() && !call.arq.failed());
    CHECK(call.rx.takeDelivered().size() == 6);
}

ULTRA_TEST(aSenderTwoChangesAwayRecovers) {
    // Codex on #137: A at 3 misses B's command to 2; two misread failures at 3 leave B naming 1
    // on A's own parity. No mark can tell 1 from 3 then; A's step-down does.
    Call call(kRung3, 6);
    call.turn(kRung1, false, true, kRung2);  // B commands 2, the ACK lost
    call.turn(kRung1, true, false, kRung1);  // misread: B adopts 2 provisionally
    call.turn(kRung1, true, false, kRung1);  // misread again: confirmed; B commands 1
    call.runOutAtRung1();
    CHECK(call.arq.done() && !call.arq.failed());
    CHECK(call.rx.takeDelivered().size() == 6);
}
