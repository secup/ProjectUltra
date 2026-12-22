#include <cstdint>
#include <numeric>
#include <random>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"

// The reach (docs/design/link.md): one hole leaves the next burst its new frames, and a frame past
// the ACK's mask is neither held nor lost until the word can name it.
using namespace ultra;
using link::ArqReceiver;
using link::ArqSender;
using Seqs = std::vector<std::uint16_t>;

namespace {

constexpr std::size_t kWindow = 13;

ArqSender senderOf(int frames) {
    ArqSender tx(kWindow);
    for (int n = 0; n < frames; ++n)
        tx.push({.offset = static_cast<std::uint32_t>(n), .bytes = {static_cast<std::uint8_t>(n)}});
    return tx;
}

wire::AckWord ackOf(const ArqReceiver& rx) {
    return rx.ack(kNoRung, wire::DriveAdvice::Hold);
}

Seqs span(std::uint16_t first, std::size_t count) {
    Seqs seqs(count);
    std::iota(seqs.begin(), seqs.end(), first);
    return seqs;
}

// One burst with its first member lost and the rest received, then its ACK.
Seqs turnLosingTheFirst(ArqSender& tx, ArqReceiver& rx) {
    Seqs burst = tx.nextBurst();
    for (std::size_t i = 1; i < burst.size(); ++i)
        rx.receive(burst[i], tx.piece(burst[i]));
    CHECK(tx.onAck(ackOf(rx)));
    return burst;
}

}  // namespace

ULTRA_TEST(aLostFirstFrameLeavesTheNextBurstItsNewFrames) {
    ArqSender tx = senderOf(100);
    ArqReceiver rx;
    CHECK(turnLosingTheFirst(tx, rx) == span(0, 13));
    Seqs second = span(12, 13);
    second.front() = 0;  // 0, then 13..24
    CHECK(turnLosingTheFirst(tx, rx) == second);
    // The mask ends at 15: 16..24 are unreported, 13..15 held, 0 owed and reported missing.
    for (std::uint16_t seq = 16; seq <= 24; ++seq)
        CHECK(tx.unreported(seq));
    CHECK(!tx.owes(13) && !tx.owes(15) && tx.owes(0) && !tx.unreported(0));
    // Lost a third time: the reach's last new frame, 25, then the unreported ones, oldest first.
    // The slots left repeat the burst from the hole.
    CHECK((tx.nextBurst() == Seqs{0, 25, 16, 17, 18, 19, 20, 21, 22, 23, 24, 0, 25}));
    // The hole fills: the word speaks for everything at once.
    rx.receive(0, tx.piece(0));
    CHECK(rx.next() == 25);
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.base() == 25 && !tx.unreported(25));
    CHECK(tx.nextBurst() == span(25, 13));
}

ULTRA_TEST(anUnreportedFrameOnceNamedMissingGoesBeforeNewOnes) {
    ArqSender tx = senderOf(100);
    ArqReceiver rx;
    (void)turnLosingTheFirst(tx, rx);
    for (const std::uint16_t seq : tx.nextBurst())  // 0, 13..24
        if (seq != 0 && seq != 20) rx.receive(seq, tx.piece(seq));
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.unreported(20));
    rx.receive(0, tx.piece(0));
    (void)tx.nextBurst();
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.base() == 20 && tx.owes(20) && !tx.unreported(20));
    const Seqs next = tx.nextBurst();
    CHECK(next[0] == 20 && next[1] == 25 && next[2] == 26);
}

ULTRA_TEST(theTailWaitsForWhatOneBurstCannotCarry) {
    ArqSender tx = senderOf(26);
    ArqReceiver rx;
    CHECK(!tx.tailDue());  // 26 owed, all within the reach: two bursts
    (void)turnLosingTheFirst(tx, rx);
    CHECK(!tx.tailDue());  // 0 and 13..25: one frame too many
    (void)turnLosingTheFirst(tx, rx);
    CHECK(tx.tailDue() == 11U);  // 0, 25 and the unreported 16..24
}

// Random losses and lost ACKs, across the seq wrap: every byte arrives once and in order, no burst
// passes the reach, and the span stays under the ACK's group.
ULTRA_TEST(aLossyTransferDeliversEveryFrameOnce) {
    std::mt19937 random(7);
    const auto chance = [&](unsigned percent) { return random() % 100 < percent; };
    constexpr std::uint32_t kFrames = 66000;
    ArqSender tx(16);
    ArqReceiver rx;
    for (std::uint32_t n = 0; n < kFrames; ++n)
        tx.push({.offset = n, .bytes = {0}});
    std::uint32_t delivered = 0;
    bool ordered = true;
    bool bounded = true;
    while (!tx.done() && !tx.failed()) {
        for (const std::uint16_t seq : tx.nextBurst()) {
            bounded = bounded && static_cast<std::uint16_t>(seq - tx.base()) < link::kMaxReach;
            if (!chance(20)) rx.receive(seq, tx.piece(seq));
        }
        for (const link::StreamPiece& piece : rx.takeDelivered())
            ordered = ordered && piece.offset == delivered++;
        if (chance(10))
            tx.onNoAck();
        else
            CHECK(tx.onAck(ackOf(rx)));
    }
    CHECK(tx.done() && ordered && bounded);
    CHECK(delivered == kFrames);
}
