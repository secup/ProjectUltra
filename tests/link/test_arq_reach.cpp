#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "wire/field_widths.hpp"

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

// What a re-cut would send again: the bytes held past the mask, apart from those the ACK claims.
ULTRA_TEST(theReceiverTellsClaimedBytesFromUnreportedOnes) {
    ArqReceiver rx;
    const auto hold = [&](std::uint16_t seq, std::size_t bytes) {
        rx.receive(seq, {.offset = 100U * seq, .bytes = std::vector<std::uint8_t>(bytes)});
    };
    hold(1, 3);
    hold(15, 5);
    hold(16, 7);
    hold(31, 11);
    const auto claims = [&](std::vector<std::uint32_t> offsets) {
        return std::ranges::equal(rx.claimed(), offsets, {}, &link::StreamInterval::offset);
    };
    CHECK(claims({100, 1500}) && rx.claimed()[1].length == 5 && rx.unreportedBytes() == 18);
    CHECK(rx.heldAhead().size() == 4);  // the two past the mask as well
    hold(0, 1);                         // next is 2: 16 comes within the mask
    CHECK(claims({1500, 1600}) && rx.unreportedBytes() == 11);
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

// Frames held past the mask when the rung changes: the sender never heard of them, so it cuts their
// bytes again at another capacity. The adoption gives up every held frame, and the pieces of the
// new cut lie over them byte for byte. The first starts put the hole, the held frames and the new
// epoch on either side of the seq wrap.
ULTRA_TEST(aRecutOverFramesHeldPastTheMaskDeliversTheFile) {
    constexpr std::size_t kCapacity = 8;
    constexpr std::size_t kNewCapacity = 5;
    for (const std::size_t start : {std::size_t{0}, std::size_t{65508}, std::size_t{65520}}) {
        const std::vector<std::uint8_t> data =
            link_fixture::noiseFile((start + 60) * kCapacity - link::kFileHeaderBytes);
        ArqSender tx(kWindow);
        ArqReceiver rx;
        link::FileAssembler file;
        for (link::StreamPiece& piece : link_fixture::piecesOf(data, kCapacity))
            tx.push(std::move(piece));
        const auto turn = [&](std::size_t lost) {
            const Seqs burst = tx.nextBurst();
            (void)rx.adopt(tx.epoch(), tx.origin() & wire::kWindowBaseMask, wire::kWindowBaseBits);
            for (std::size_t slot = lost; slot < burst.size(); ++slot)
                rx.receiveIn(tx.epoch(), burst[slot], tx.piece(burst[slot]));
            for (const link::StreamPiece& piece : rx.takeDelivered())
                file.add(piece.offset, piece.bytes);
            CHECK(tx.onAck(ackOf(rx)));
        };
        for (std::size_t sent = 0; sent < start; sent += kWindow) {
            tx.setWindow(std::min(kWindow, start - sent));
            turn(0);
        }
        tx.setWindow(kWindow);
        turn(1);
        turn(1);
        const auto hole = static_cast<std::uint16_t>(start);
        const auto last = static_cast<std::uint16_t>(start + 24);
        CHECK(tx.base() == hole && rx.next() == hole);
        CHECK(tx.unreported(last) && !rx.receive(last, tx.piece(last)));  // held, not reported
        CHECK(tx.recut(kNewCapacity, kWindow));
        // The adoption alone gives up all 24, the nine past the mask too: a resend would hide one
        // it dropped.
        CHECK(rx.adopt(tx.epoch(), tx.origin() & wire::kWindowBaseMask, wire::kWindowBaseBits));
        std::vector<std::size_t> given;
        for (const link::StreamPiece& piece : rx.takeDelivered()) {
            given.push_back(piece.offset / kCapacity - start);
            file.add(piece.offset, piece.bytes);
        }
        std::ranges::sort(given);
        CHECK(given.size() == 24 && given.front() == 1 && given.back() == 24);
        CHECK(std::ranges::adjacent_find(given) == given.end());
        for (int i = 0; i < 100 && !tx.done(); ++i)
            turn(0);
        const bool complete = file.status() == link::FileAssembler::Status::Complete;
        CHECK(tx.done() && complete && std::ranges::equal(file.file(), data));
    }
}

// The reach spends seqs sooner, but never a step down: a hole, then two unheard bursts at each
// rung. The third re-cut finds 51 seqs sent and takes the 12 left, and its answer frees the span.
ULTRA_TEST(aHoleBeforeSilenceLeavesTheSenderItsThreeRecuts) {
    ArqSender tx = senderOf(200);
    ArqReceiver rx;
    (void)turnLosingTheFirst(tx, rx);
    for (int rung = 0; rung < 3; ++rung) {
        for (int unheard = 0; unheard < 2; ++unheard) {
            CHECK(tx.nextBurst().size() == kWindow);
            tx.onNoAck();
        }
        CHECK(tx.recut(1, kWindow));
    }
    CHECK(tx.origin() == 51 && tx.openEpochs() == link::kMaxOpenEpochs);
    Seqs last = span(51, kWindow);
    last.back() = 51;
    CHECK(tx.nextBurst() == last);
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    for (const std::uint16_t seq : last)
        rx.receive(seq, tx.piece(seq));
    CHECK(tx.onAck(ackOf(rx)));
    CHECK(tx.base() == 63 && tx.openEpochs() == 1);
    CHECK(tx.nextBurst() == span(63, kWindow));
}

// Pieces of a new cut may lie over bytes the adoption placed: the ACK claims them, but the hole is
// still there. Counting them as progress again would call the file finished with 152 bytes missing.
ULTRA_TEST(aClaimedPieceOverPlacedBytesDoesNotShrinkTheHole) {
    constexpr std::size_t kStream = 7850;
    ArqSender tx(kWindow);
    ArqReceiver rx;
    link::FileAssembler file(wire::kNoStation, kStream);
    for (link::StreamPiece& piece : link_fixture::piecesOf(
             link_fixture::noiseFile(kStream - link::kFileHeaderBytes), 314))  // 25 frames
        tx.push(std::move(piece));
    (void)turnLosingTheFirst(tx, rx);
    (void)turnLosingTheFirst(tx, rx);
    CHECK(tx.recut(152, kWindow));
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    for (const link::StreamPiece& piece : rx.takeDelivered())
        file.add(piece.offset, piece.bytes);
    CHECK(file.missingBytes(rx.claimed()) == 314U);  // the frame lost twice
    const Seqs burst = turnLosingTheFirst(tx, rx);
    std::size_t claimed = 0;
    for (const link::StreamInterval& piece : rx.claimed())
        claimed += piece.length;
    CHECK(claimed == 1682);  // of which 162 fill the hole
    CHECK(file.missingBytes(rx.claimed()) == 152U);
    rx.receive(burst.front(), tx.piece(burst.front()));
    for (const link::StreamPiece& piece : rx.takeDelivered())
        file.add(piece.offset, piece.bytes);
    CHECK(file.missingBytes(rx.claimed()) == 0U);
    CHECK(file.status() == link::FileAssembler::Status::Complete);
}
