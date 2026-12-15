#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <set>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "link/stream_piece.hpp"

using namespace ultra;
using link::ArqReceiver;
using link::ArqSender;

namespace {

// Frame n's piece: two bytes at stream offset 2n (ARQ carries it whole, whatever it holds).
link::StreamPiece payloadOf(int n) {
    return {.offset = static_cast<std::uint32_t>(2 * n),
            .bytes = {static_cast<std::uint8_t>(n), 0xA5}};
}

wire::AckWord ackOf(const ArqReceiver& rx) {
    return rx.ack(kNoRung, wire::DriveAdvice::Hold);
}

// Delivers the burst's frames to `rx` except those in `lost`.
void carry(ArqSender& tx, ArqReceiver& rx, const std::vector<std::uint16_t>& burst,
           const std::set<std::uint16_t>& lost) {
    for (const std::uint16_t seq : burst)
        if (!lost.contains(seq)) rx.receive(seq, tx.piece(seq));
}

}  // namespace

ULTRA_TEST(aCleanStreamIsDeliveredInOrderAndRetired) {
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 7; ++n)
        tx.push(payloadOf(n));
    int bursts = 0;
    while (!tx.done()) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        CHECK(burst.size() == 3);  // the last: 6 6 6
        carry(tx, rx, burst, {});
        CHECK(tx.onAck(ackOf(rx)));
        ++bursts;
    }
    CHECK(bursts == 3);  // 3 + 3 + 1
    const std::vector<link::StreamPiece> got = rx.takeDelivered();
    CHECK(got.size() == 7);
    for (std::size_t n = 0; n < got.size(); ++n)
        CHECK(got[n] == payloadOf(static_cast<int>(n)));
}

ULTRA_TEST(aHoleGoesFirstInTheNextBurst) {
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 6; ++n)
        tx.push(payloadOf(n));
    const std::vector<std::uint16_t> first = tx.nextBurst();  // 0 1 2
    carry(tx, rx, first, {1});
    const wire::AckWord ack = ackOf(rx);
    CHECK(ack.group == 1 && ack.frame_mask == 0b10);  // expects 1, holds 2
    CHECK(tx.onAck(ack));
    CHECK(tx.base() == 1);
    // The window runs from the hole: 1 again, 2 is retired, then 3; the third slot repeats 1.
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{1, 3, 1}));
}

ULTRA_TEST(aLostAckResendsTheSameFramesAndLosesNothing) {
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 3; ++n)
        tx.push(payloadOf(n));
    const std::vector<std::uint16_t> burst = tx.nextBurst();
    carry(tx, rx, burst, {});
    tx.onNoAck();
    CHECK(tx.missedAcks() == 1);
    CHECK(tx.nextBurst() == burst);
    carry(tx, rx, burst, {});  // duplicates: not stored again
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.done() && tx.missedAcks() == 0);
    CHECK(rx.takeDelivered().size() == 3);
}

ULTRA_TEST(aDuplicateOrFarFrameIsNotStored) {
    ArqReceiver rx;
    CHECK(!rx.receive(16, payloadOf(16)));  // past the window 0..15
    CHECK(rx.receive(15, payloadOf(15)));
    CHECK(!rx.receive(15, payloadOf(15)));
    CHECK(rx.receive(0, payloadOf(0)));
    CHECK(!rx.receive(0, payloadOf(0)));  // delivered: below the window now
    CHECK(rx.next() == 1);
    CHECK(rx.receive(16, payloadOf(16)));  // the window is 1..16 now
}

ULTRA_TEST(anAckThatCannotBeAboutTheStreamChangesNothing) {
    ArqSender tx(3);
    for (int n = 0; n < 3; ++n)
        tx.push(payloadOf(n));
    tx.nextBurst();  // 0 1 2 sent
    const wire::AckWord good{.type = wire::AckType::Ack,
                             .group = 1,
                             .frame_mask = 0b10,
                             .rung = kNoRung,
                             .drive = wire::DriveAdvice::Hold,
                             .move_epoch = 0};
    wire::AckWord close = good;
    close.type = wire::AckType::Close;
    wire::AckWord epoch = good;
    epoch.move_epoch = 1;
    wire::AckWord beyond = good;
    beyond.group = 4;  // expects a seq never sent
    wire::AckWord unsent = good;
    unsent.frame_mask = 0b100;  // holds seq 3, never sent
    wire::AckWord expected = good;
    expected.frame_mask = 0b11;  // holds the seq it says it expects
    for (const wire::AckWord& bad : {close, epoch, beyond, unsent, expected}) {
        CHECK(!tx.onAck(bad));
        CHECK(tx.base() == 0);
    }
    CHECK(tx.onAck(good));
    CHECK(tx.base() == 1);
}

ULTRA_TEST(aStaleAckIsHarmless) {
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 6; ++n)
        tx.push(payloadOf(n));
    carry(tx, rx, tx.nextBurst(), {});
    const wire::AckWord old = ackOf(rx);  // expects 3
    CHECK(tx.onAck(old));
    carry(tx, rx, tx.nextBurst(), {});
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(!tx.onAck(old));  // arrives late: its group lies before the base
    CHECK(tx.done());
}

ULTRA_TEST(aRepeatInOneBurstIsOneSend) {
    ArqSender tx(4);
    tx.push(payloadOf(0));
    for (int send = 0; send < link::kMaxSends; ++send) {
        CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 0, 0, 0}));
        tx.onNoAck();
    }
    CHECK(tx.nextBurst().empty() && tx.failed());
}

ULTRA_TEST(aFrameFailsAfterTenSends) {
    ArqSender tx(1);
    tx.push(payloadOf(0));
    for (int send = 0; send < link::kMaxSends; ++send) {
        CHECK(tx.nextBurst().size() == 1);
        tx.onNoAck();
    }
    CHECK(tx.nextBurst().empty());
    CHECK(tx.failed());
}

ULTRA_TEST(seqsWrapPastTheirSixteenBits) {
    ArqSender tx(3);
    ArqReceiver rx;
    std::size_t delivered = 0;
    for (int n = 0; n < 70000; ++n) {
        tx.push(payloadOf(n));
        if (tx.done()) continue;
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        carry(tx, rx, burst,
              n % 5 == 0 ? std::set<std::uint16_t>{burst.front()} : std::set<std::uint16_t>{});
        CHECK(tx.onAck(ackOf(rx)));
        delivered += rx.takeDelivered().size();
    }
    while (!tx.done()) {
        carry(tx, rx, tx.nextBurst(), {});
        CHECK(tx.onAck(ackOf(rx)));
    }
    delivered += rx.takeDelivered().size();
    CHECK(delivered == 70000);
    CHECK(!tx.failed());
}

ULTRA_TEST(anOldAckSixtyFourSeqsLaterAnswersNothing) {
    // Codex on #123: the 6-bit group maps a word 64 seqs old into the current span. A word counts
    // only as the answer to the burst in flight, and each burst is answered once.
    ArqSender tx(1);
    ArqReceiver rx;
    for (int n = 0; n <= 64; ++n)
        tx.push(payloadOf(n));
    carry(tx, rx, tx.nextBurst(), {});
    const wire::AckWord old = ackOf(rx);  // expects 1
    CHECK(tx.onAck(old));
    for (int n = 1; n < 64; ++n) {
        carry(tx, rx, tx.nextBurst(), {});
        CHECK(tx.onAck(ackOf(rx)));
    }
    CHECK(tx.nextBurst() == std::vector<std::uint16_t>{64});  // lost on the air
    tx.onNoAck();                                             // its window decided: no ACK
    CHECK(!tx.onAck(old));                                    // a late copy of the old word
    CHECK(!tx.done() && tx.base() == 64);
}

ULTRA_TEST(anAckWithNoBurstInFlightIsRefused) {
    ArqSender tx(2);
    ArqReceiver rx;
    CHECK(!tx.onAck(ackOf(rx)));  // nothing sent
    tx.push(payloadOf(0));
    CHECK(!tx.onAck(ackOf(rx)));  // queued, not sent
    carry(tx, rx, tx.nextBurst(), {});
    CHECK(tx.awaitingAck());
    CHECK(tx.onAck(ackOf(rx)) && tx.done());
    CHECK(!tx.awaitingAck());
    CHECK(!tx.onAck(ackOf(rx)));  // after completion
    tx.onNoAck();                 // no burst awaits: not a miss
    CHECK(tx.missedAcks() == 0);
}

ULTRA_TEST(aLongQueueAndAShrinkingWindowKeepTheStream) {
    // Codex on #123: a queue far past the window (the whole file at once), and a window shrunk
    // from 3 to 1 with frames sent at 3 still unacknowledged.
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 70000; ++n)
        tx.push(payloadOf(n));
    std::size_t delivered = 0;
    carry(tx, rx, tx.nextBurst(), {0, 1, 2});
    CHECK(tx.onAck(ackOf(rx)));  // nothing held: 0..2 stay in flight
    tx.setWindow(1);
    int bursts = 0;
    while (!tx.done() && !tx.failed() && bursts < 200000) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        carry(tx, rx, burst, {});
        CHECK(tx.onAck(ackOf(rx)));
        delivered += rx.takeDelivered().size();
        if (bursts == 10) tx.setWindow(3);
        ++bursts;
    }
    CHECK(tx.done() && !tx.failed());
    CHECK(delivered == 70000);
}

ULTRA_TEST(aTransferWithNoProgressFailsWhateverTheRungChanges) {
    // Codex on #141: rung changes restart the sends, so a loss pattern that keeps changing rungs
    // would otherwise never fail. Here a change every 4 bursts, every ACK heard and empty, every
    // other burst unanswered: the frames never reach kMaxSends, and the transfer still fails on
    // the 30th burst with nothing newly acknowledged.
    static_assert(link::kRobustDataRungs == 3 && link::kMaxBurstsWithoutProgress == 30);
    ArqSender tx(2);
    ArqReceiver rx;  // decodes nothing
    for (int n = 0; n < 4; ++n)
        tx.push(payloadOf(n));
    for (int burst = 1; burst <= link::kMaxBurstsWithoutProgress; ++burst) {
        CHECK(!tx.nextBurst().empty());
        if (burst % 2 == 0)
            CHECK(tx.onAck(ackOf(rx)));
        else
            tx.onNoAck();
        CHECK(tx.burstsWithoutProgress() == burst);
        CHECK(tx.failed() == (burst == link::kMaxBurstsWithoutProgress));
        if (burst % 4 == 0) tx.freshSends();  // a rung change
    }
    CHECK(tx.nextBurst().empty());
}

ULTRA_TEST(aNewlyAcknowledgedFrameIsProgress) {
    // Progress is a frame acknowledged for the first time; the same word again is none.
    ArqSender tx(2);
    ArqReceiver rx;
    for (int n = 0; n < 4; ++n)
        tx.push(payloadOf(n));
    tx.nextBurst();
    tx.onNoAck();
    std::vector<std::uint16_t> burst = tx.nextBurst();
    CHECK(tx.burstsWithoutProgress() == 1);
    carry(tx, rx, burst, {0});  // only 1 arrives: masked, not retired
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.burstsWithoutProgress() == 0 && tx.base() == 0);
    tx.nextBurst();
    CHECK(tx.onAck(ackOf(rx)));  // the same word: nothing new
    CHECK(tx.burstsWithoutProgress() == 1);
    burst = tx.nextBurst();
    carry(tx, rx, burst, {});
    CHECK(tx.onAck(ackOf(rx)));  // 0 delivered: retires 0 and 1
    CHECK(tx.burstsWithoutProgress() == 0 && tx.base() == 2);
}

namespace {

// A sender of four frames at W 3 with 29 bursts answered in a row and nothing acknowledged: a
// rung change every 4 bursts keeps each frame under kMaxSends. Its 30th burst is out.
ArqSender atStreak29() {
    ArqSender tx(3);
    for (int n = 0; n < 4; ++n)
        tx.push(payloadOf(n));
    for (int burst = 1; burst < link::kMaxBurstsWithoutProgress; ++burst) {
        (void)tx.nextBurst();
        tx.onNoAck();
        if (burst % 4 == 0) tx.freshSends();
    }
    tx.freshSends();
    CHECK(tx.burstsWithoutProgress() == link::kMaxBurstsWithoutProgress - 1 && !tx.failed());
    CHECK(!tx.nextBurst().empty());
    return tx;
}

}  // namespace

ULTRA_TEST(onlyNewProgressSavesTheLastBurst) {
    // Codex on #142, at the boundary: the 30th answer.
    {
        ArqSender tx = atStreak29();
        ArqReceiver rx;
        rx.receive(1, tx.piece(1));  // a first mask bit
        CHECK(tx.onAck(ackOf(rx)) && tx.burstsWithoutProgress() == 0 && !tx.failed());
    }
    {
        ArqSender tx = atStreak29();
        CHECK(tx.onAck(ackOf(ArqReceiver{})) && tx.failed());  // heard, nothing new
    }
    {
        ArqSender tx = atStreak29();
        ArqReceiver rx;
        wire::AckWord impossible = ackOf(rx);
        impossible.group = 9;
        CHECK(!tx.onAck(impossible));  // refused: not an answer, not counted
        CHECK(tx.burstsWithoutProgress() == link::kMaxBurstsWithoutProgress - 1);
        tx.onNoAck();  // its window closes as a miss, once
        CHECK(tx.failed());
        tx.onNoAck();  // a repeated callback with no burst awaiting
        CHECK(tx.burstsWithoutProgress() == link::kMaxBurstsWithoutProgress);
        // A rung change cannot revive it.
        tx.setWindow(1);
        tx.freshSends();
        CHECK(tx.nextBurst().empty() && tx.failed());
    }
}

ULTRA_TEST(aMaskBitBeyondAShrunkWindowIsProgress) {
    // Codex on #142: 0, 1, 2 at W 3; B holds 2 and its ACK is lost; the window shrinks to 1 and
    // the resent 0 is lost too. B's next word newly acknowledges 2 while the base stays 0.
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < 3; ++n)
        tx.push(payloadOf(n));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1, 2}));
    rx.receive(2, tx.piece(2));
    tx.onNoAck();
    tx.setWindow(1);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0}));
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.burstsWithoutProgress() == 0 && tx.base() == 0);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0}));
    CHECK(tx.onAck(ackOf(rx)));  // the same word: nothing new
    CHECK(tx.burstsWithoutProgress() == 1);
    std::vector<std::uint16_t> burst = tx.nextBurst();
    CHECK((burst == std::vector<std::uint16_t>{0}));
    carry(tx, rx, burst, {});
    CHECK(tx.onAck(ackOf(rx)) && tx.base() == 1);
    burst = tx.nextBurst();
    CHECK((burst == std::vector<std::uint16_t>{1}));  // 2 is never sent again
    carry(tx, rx, burst, {});
    CHECK(tx.onAck(ackOf(rx)) && tx.done());
    const std::vector<link::StreamPiece> delivered = rx.takeDelivered();
    CHECK(delivered.size() == 3 && delivered[0] == payloadOf(0) && delivered[2] == payloadOf(2));
}

// The call trace's two readings of the sender, across the seq wrap with holes and repeats: each
// slot's unwrapped seq is its frame's index in the stream, and the ACKs' newly acknowledged
// intervals name every byte exactly once (a lost ACK names none).
ULTRA_TEST(unwrappedSeqsAndNewlyAckedBytesFollowTheStream) {
    constexpr int kFrames = 70'000;
    ArqSender tx(3);
    ArqReceiver rx;
    for (int n = 0; n < kFrames; ++n)
        tx.push(payloadOf(n));
    std::vector<int> acked(kFrames, 0);
    int burst_count = 0;
    while (!tx.done()) {
        const std::vector<std::uint16_t> burst = tx.nextBurst();
        for (const std::uint16_t seq : burst)
            CHECK(tx.unwrapped(seq) == tx.piece(seq).offset / 2);
        carry(tx, rx, burst,
              ++burst_count % 5 == 0 ? std::set<std::uint16_t>{burst.front()}
                                     : std::set<std::uint16_t>{});
        if (burst_count % 7 == 0) {
            tx.onNoAck();
            CHECK(tx.newlyAcked().empty());
            continue;
        }
        CHECK(tx.onAck(ackOf(rx)));
        for (const ArqSender::Interval& interval : tx.newlyAcked()) {
            CHECK(interval.length == 2 && interval.offset % 2 == 0);
            ++acked[interval.offset / 2];
        }
    }
    CHECK(std::all_of(acked.begin(), acked.end(), [](int n) { return n == 1; }));
}
