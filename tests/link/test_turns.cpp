#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"
#include "check.hpp"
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
constexpr SampleTime kAckSamples = 99840;  // an ACK's length

std::vector<std::uint8_t> payloadOf(int n) {
    return {static_cast<std::uint8_t>(n)};
}

}  // namespace

ULTRA_TEST(aTransferAlternatesBurstsAndAcksInTheirWindows) {
    ArqSender arq(3);
    ArqReceiver rx;
    for (int n = 0; n < 7; ++n)
        arq.push(payloadOf(n));
    link::SenderTurns turns(arq, kA);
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
    link::SenderTurns turns(arq, kA);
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
    link::SenderTurns turns(arq, kA);
    CHECK(turns.next(0).has_value());
    CHECK(!turns.next(1000000).has_value());
}

ULTRA_TEST(anUnusableWordClosesTheWindowAsAMiss) {
    // Codex on #123: a sealed word whose group the sender never sent, as its window's only event.
    ArqSender arq(1);
    ArqReceiver rx;
    arq.push(payloadOf(0));
    link::SenderTurns turns(arq, kA);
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
