// The sender's half of the anchor rule (link.md, The anchor): a burst may go without its anchor
// only when the answer to the burst before it was applied and said so.

#include <cmath>
#include <cstdint>
#include <optional>

#include "base/sample_time.hpp"
#include "check.hpp"
#include "link/link_fixture.hpp"
#include "link/turns.hpp"

using namespace ultra;
using link::ArqReceiver;
using link::ArqSender;

using namespace link_fixture;

namespace {

// A sender of `frames` one-frame bursts and its receiver.
struct Pair {
    ArqSender arq{1};
    ArqReceiver rx;
    link::SenderTurns turns;

    explicit Pair(int frames) : turns(arq, kA, {kRung2}, fixedWindow(1), 0) {
        for (int n = 0; n < frames; ++n)
            arq.push(payloadOf(n));
    }

    // The next burst, sent and received; its end.
    std::optional<link::BurstPlan> send(SampleTime now, SampleTime& end) {
        std::optional<link::BurstPlan> plan = turns.next(now);
        if (!plan) return std::nullopt;
        end = plan->not_before + kChirp + kSlot;
        turns.sent(end);
        for (const std::uint16_t seq : plan->seqs)
            rx.receive(seq, arq.piece(seq));
        return plan;
    }

    wire::AckWord word(bool anchor_optional, RungCode rung = kNoRung) {
        wire::AckWord out = rx.ack(rung, wire::DriveAdvice::Hold);
        out.anchor_optional = anchor_optional;
        return out;
    }
};

}  // namespace

ULTRA_TEST(aCallsFirstBurstKeepsItsAnchor) {
    Pair p(1);
    SampleTime end = 0;
    const std::optional<link::BurstPlan> plan = p.send(0, end);
    CHECK(plan.has_value() && !plan->anchor_optional);
}

ULTRA_TEST(onlyAnAppliedWordWithTheFlagLetsTheNextBurstDropIt) {
    Pair p(3);
    SampleTime end = 0;
    CHECK(p.send(0, end).has_value());
    CHECK(p.turns.acked(p.word(true), end + kAckSamples));
    const SampleTime ack_end = end + kAckSamples;
    const std::optional<link::BurstPlan> second = p.send(end + 2 * kAckSamples, end);
    CHECK(second.has_value() && second->anchor_optional);
    // The latest start the receiver searches: its reply window from the ACK's end as heard here,
    // less the round trip (heard a path's delay late, its own window a round trip wide).
    if (second)
        CHECK(second->anchor_deadline ==
              ack_end + kB.my_deaf_after + 2 * wire::kReplyGuard + wire::kMaxAnswerLateness);
    // The flag clear: the anchor goes.
    CHECK(p.turns.acked(p.word(false), end + kAckSamples));
    const std::optional<link::BurstPlan> third = p.send(end + 2 * kAckSamples, end);
    CHECK(third.has_value() && !third->anchor_optional);
}

ULTRA_TEST(aMissedAnswerAnchorsTheResend) {
    Pair p(2);
    SampleTime end = 0;
    CHECK(p.send(0, end).has_value());
    CHECK(p.turns.acked(p.word(true), end + kAckSamples));
    CHECK(p.send(end + 2 * kAckSamples, end).has_value());
    p.turns.missed(kAckSamples);
    const std::optional<link::BurstPlan> resend = p.turns.next(end + 10 * kAckSamples);
    CHECK(resend.has_value() && !resend->anchor_optional);
}

ULTRA_TEST(anUnusableWordsFlagIsNotObeyed) {
    Pair p(2);
    SampleTime end = 0;
    CHECK(p.send(0, end).has_value());
    wire::AckWord impossible = p.word(true);
    impossible.group = 2;  // a group the sender never sent
    CHECK(!p.turns.acked(impossible, end + kAckSamples));
    const std::optional<link::BurstPlan> resend = p.turns.next(end + 10 * kAckSamples);
    CHECK(resend.has_value() && !resend->anchor_optional);
}

ULTRA_TEST(aWordCommandingTheSendersOwnRungIsNotObeyed) {
    // The receiver holds the sender at another rung: its view of the next burst is not this one's.
    Pair p(2);
    SampleTime end = 0;
    CHECK(p.send(0, end).has_value());
    CHECK(p.turns.acked(p.word(true, kRung2), end + kAckSamples));
    CHECK(p.turns.lastFate() == link::AckFate::OwnRung);
    const std::optional<link::BurstPlan> next = p.send(end + 2 * kAckSamples, end);
    CHECK(next.has_value() && !next->anchor_optional);
}

ULTRA_TEST(theFloorKeepsEveryAnchorUntilTheStudyPasses) {
    CHECK(std::isinf(link::kChirplessFloorDb) && link::kChirplessFloorDb > 0);
}
