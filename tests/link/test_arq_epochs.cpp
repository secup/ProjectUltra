// The re-cut and its epochs at the ARQ boundary (docs/design/link.md, Abandoned seqs, and what an
// ACK may retire): a sender and a receiver over a lossy turn, each case again across the 16-bit
// seq wrap. The receiver's bytes go through the file assembler, so a misplaced or lost byte fails
// the file.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

namespace {

constexpr std::size_t kWide = 13;   // the wideband window
constexpr std::size_t kNarrow = 9;  // a smaller window after a step down
constexpr std::size_t kCapacity = 8;
constexpr std::uint16_t kBaseFieldMask = (1U << wire::kWindowBaseBits) - 1U;

// What reaches the other end of one turn: the burst's descriptor, each slot's member, its ACK.
struct Turn {
    bool descriptor = true;
    std::function<bool(std::size_t slot)> member = [](std::size_t) { return true; };
    bool ack = true;
};

Turn clean() {
    return {};
}
Turn lost() {
    return {.descriptor = false, .member = [](std::size_t) { return false; }, .ack = false};
}

struct Link {
    ArqSender sender;
    ArqReceiver receiver;
    FileAssembler file;
    std::vector<std::uint8_t> data;
    std::size_t delivered_bytes = 0;

    explicit Link(std::size_t bytes, std::size_t window = kWide) : sender(window), data(bytes) {
        for (std::size_t i = 0; i < bytes; ++i)
            data[i] = static_cast<std::uint8_t>((i * 7U + 3U) & 0xFFU);
        for (StreamPiece& piece : cutFile(data, kCapacity))
            sender.push(std::move(piece));
    }

    // One burst and its answer; false if no burst was due. Returns the ACK's verdict through
    // `answered` (onAck's) when one came.
    bool turn(const Turn& turn, bool* answered = nullptr) {
        const std::vector<std::uint16_t> burst = sender.nextBurst();
        if (burst.empty()) return false;
        const std::uint8_t epoch = sender.epoch();
        if (turn.descriptor)
            (void)receiver.adopt(epoch, sender.origin() & kBaseFieldMask, wire::kWindowBaseBits);
        for (std::size_t slot = 0; slot < burst.size(); ++slot)
            if (turn.member(slot))
                (void)receiver.receiveIn(epoch, burst[slot], sender.piece(burst[slot]));
        drain();
        if (!turn.ack) {
            sender.onNoAck();
            return true;
        }
        const bool took = sender.onAck(receiver.ack(RungCode{4}, wire::DriveAdvice::Hold));
        if (answered != nullptr) *answered = took;
        if (!took) sender.onNoAck();
        return true;
    }

    void drain() {
        for (const StreamPiece& piece : receiver.takeDelivered()) {
            delivered_bytes += piece.bytes.size();
            file.add(piece.offset, piece.bytes);
        }
    }

    // Clean turns until the transfer completes (or a bound passes).
    void finish() {
        for (int i = 0; i < 100000 && !sender.done() && !sender.failed(); ++i)
            (void)turn(clean());
    }

    bool delivered() const {
        return file.status() == FileAssembler::Status::Complete &&
               std::equal(data.begin(), data.end(), file.file().begin(), file.file().end());
    }
};

// A stream long enough to run `frames` frames before the case, plus room for it.
std::size_t bytesFor(std::size_t frames) {
    return (frames + 200) * kCapacity - kFileHeaderBytes;
}

// Clean turns until the sender's base has advanced `frames` seqs (from 0, so mod 2^16).
void advance(Link& link, std::size_t frames) {
    std::size_t done = 0;
    while (done + kWide <= frames) {
        CHECK(link.turn(clean()));
        done += kWide;
    }
    CHECK(link.sender.base() == static_cast<std::uint16_t>(done));
    CHECK(link.receiver.next() == link.sender.base());
}

// The starts each case runs from: seq 0, and just below the 16-bit wrap.
constexpr std::size_t kStarts[] = {0, 65520};

}  // namespace

// A re-cut keeps every acknowledged frame and cuts only the holes and the unsent bytes again, under
// new seqs after the newest sent, in a new epoch; the old seqs are never sent again.
ULTRA_TEST(aRecutResendsOnlyTheUnacknowledgedBytes) {
    for (const std::size_t start : kStarts) {
        Link link(bytesFor(start + 40));
        advance(link, start);
        const auto origin = static_cast<std::uint16_t>(start);
        // Slots 2 and 5 lost: the receiver holds the rest, its ACK masks them.
        CHECK(link.turn({.member = [](std::size_t slot) { return slot != 2 && slot != 5; }}));
        CHECK(link.sender.base() == static_cast<std::uint16_t>(origin + 2));
        CHECK(link.sender.recut(5, kNarrow));
        CHECK(link.sender.epoch() == 1);
        CHECK(link.sender.origin() == static_cast<std::uint16_t>(origin + kWide));
        CHECK(link.sender.openEpochs() == 2);
        // The next burst: the holes' bytes first (one interval each, never packed together), every
        // piece within the new capacity, none of an acknowledged frame's bytes.
        const std::vector<std::uint16_t> burst = link.sender.nextBurst();
        CHECK(burst.size() == kNarrow);
        const std::uint32_t hole2 = link.sender.piece(burst[0]).offset;
        CHECK(hole2 == (start + 2) * kCapacity);
        for (const std::uint16_t seq : burst) {
            CHECK(static_cast<std::uint16_t>(seq - link.sender.origin()) < 64);
            CHECK(link.sender.piece(seq).bytes.size() <= 5);
        }
        CHECK(link.sender.piece(burst[0]).bytes.size() == 5);
        CHECK(link.sender.piece(burst[1]).bytes.size() == 3);  // hole 2 ends: a partial frame
        CHECK(link.sender.piece(burst[2]).offset == (start + 5) * kCapacity);
        link.sender.onNoAck();
        link.finish();
        CHECK(link.delivered());
    }
}

// Lose slots 2 and 3 in both epochs. Starting 13 seqs apart puts 65535 and 0
// in those holes first after the re-cut, then before it (the new base wraps).
ULTRA_TEST(aRecutAcrossTheSeqWrapDeliversEachByteOnce) {
    const Turn gaps{.member = [](std::size_t slot) { return slot != 2 && slot != 3; }};
    for (const std::size_t start : {std::size_t{65520}, std::size_t{65533}}) {
        // At five bytes per frame the 16-byte hole needs four frames and the
        // 24 unsent bytes need five. They cannot share a frame across the gap.
        const std::size_t bytes = (start + kWide + 3) * kCapacity;
        Link link(bytes - kFileHeaderBytes);
        advance(link, start);
        CHECK(link.turn(gaps));
        CHECK(link.sender.base() == static_cast<std::uint16_t>(start + 2));
        CHECK(link.sender.recut(5, kNarrow));
        const auto origin = static_cast<std::uint16_t>(start + kWide);
        CHECK(link.sender.epoch() == 1 && link.sender.origin() == origin);
        CHECK(link.turn(gaps));
        CHECK(link.receiver.epoch() == 1 && link.sender.openEpochs() == 1);
        CHECK(link.receiver.next() == static_cast<std::uint16_t>(origin + 2));
        CHECK(link.sender.base() == link.receiver.next());
        CHECK(link.turn(clean()));
        CHECK(link.sender.done() && link.delivered());
        CHECK(link.sender.base() == static_cast<std::uint16_t>(origin + kNarrow));
        CHECK(link.receiver.next() == link.sender.base());
        CHECK(link.delivered_bytes == bytes);  // before the assembler can hide duplicate bytes
    }
}

// A re-cut is refused while a burst awaits its answer, when it would open a fifth epoch, and when
// the next burst would take the span past 63; with nothing unacknowledged only the window changes.
ULTRA_TEST(aRecutIsRefusedPastItsBounds) {
    Link link(bytesFor(200));
    (void)link.sender.nextBurst();
    CHECK(!link.sender.recut(5, kNarrow));  // awaiting its answer
    link.sender.onNoAck();
    CHECK(link.sender.recut(5, kNarrow));
    // Span: 13 sent, then 9 + 9 + 9 more as three epochs open with nothing answered.
    Link span(bytesFor(200));
    CHECK(span.turn(lost()));
    for (int i = 0; i < 3; ++i) {
        CHECK(span.sender.recut(5, kNarrow));
        CHECK(span.turn(lost()));
    }
    CHECK(span.sender.openEpochs() == kMaxOpenEpochs);
    CHECK(!span.sender.recut(5, kNarrow));  // a fifth epoch
    CHECK(span.sender.epoch() == 3);
    // The span: a window that would reach past 63 is refused with an epoch still free.
    Link wide(bytesFor(200), 16);
    for (int i = 0; i < 2; ++i) {
        CHECK(wide.turn(lost()));
        CHECK(wide.sender.recut(5, 16));
    }
    CHECK(wide.turn(lost()));  // 16 + 16 + 16 = 48 sent, three epochs open
    CHECK(wide.sender.openEpochs() == 3);
    CHECK(!wide.sender.recut(5, 16));  // 48 + 16 = 64
    CHECK(wide.sender.openEpochs() == 3);
    CHECK(wide.sender.recut(5, 15));  // 48 + 15 = 63
    Link done(kCapacity * 4 - kFileHeaderBytes);
    done.finish();
    CHECK(done.sender.recut(5, kNarrow));  // nothing unacknowledged
    CHECK(done.sender.openEpochs() == 1);
}

// Codex's table: changes 13 -> 9 with descriptors, members and answers lost, then the receiver's
// real empty ACK: it retires nothing (its group is a legal next in epoch 0, at the base), the
// re-cuts stay open; the next descriptor heard is adopted and the stream is delivered exactly;
// across the wrap too.
ULTRA_TEST(lostRecutsRetireNothingUntilTheNewBaseIsEstablished) {
    for (const std::size_t start : kStarts) {
        Link link(bytesFor(start + 300));
        advance(link, start);
        CHECK(link.turn(lost()));
        for (int i = 0; i < 3; ++i) {
            CHECK(link.sender.recut(5, kNarrow));
            CHECK(link.turn(lost()));
        }
        CHECK(!link.sender.recut(5, kNarrow));  // the fourth change is not made
        CHECK(link.sender.openEpochs() == kMaxOpenEpochs);
        const auto base = static_cast<std::uint16_t>(start);
        // The receiver heard nothing: its ACK names epoch 0 at the base, and retires nothing.
        bool answered = false;
        CHECK(link.turn({.descriptor = false, .member = [](std::size_t) { return false; }},
                        &answered));
        CHECK(answered);
        CHECK(link.sender.base() == base);
        CHECK(link.sender.openEpochs() == kMaxOpenEpochs);
        CHECK(link.receiver.next() == base);
        // Then a burst heard whole: the descriptor names epoch 3, adopted at its origin; its ACK
        // confirms it and the stream completes.
        CHECK(link.turn(clean()));
        CHECK(link.receiver.epoch() == 3);
        CHECK(link.sender.openEpochs() == 1);
        link.finish();
        CHECK(link.delivered());
    }
}

// With no ACK ever heard the transfer fails, bounded: the sender never opens a fifth epoch and its
// frames run out of sends.
ULTRA_TEST(aTransferNoAckConfirmsFailsBounded) {
    Link link(bytesFor(300));
    int turns = 0;
    while (!link.sender.failed() && turns < 1000) {
        (void)link.sender.recut(5, kNarrow);
        if (!link.turn(lost())) break;
        ++turns;
    }
    CHECK(link.sender.failed());
    CHECK(link.sender.openEpochs() <= kMaxOpenEpochs);
    CHECK(turns < 1000);
}

// Codex on ee799250: 630 windows of one epoch bring next to 8190. A repeated descriptor (its base
// field 0, 8192 if read) is idempotent, and the empty ACK it draws (group 62) retires nothing;
// a real change to epoch 1 with the same 13 bits is adopted at 8192. Across the wrap the same.
ULTRA_TEST(aRepeatedDescriptorIsNotReadAgain) {
    for (const std::size_t start : {std::size_t{0}, std::size_t{57330}}) {
        Link link(bytesFor(start + 8190 + 60));
        advance(link, start + 8190);
        const auto next = static_cast<std::uint16_t>(start + 8190);
        CHECK(link.receiver.next() == next);
        // The descriptor repeating epoch 0, its base field the epoch's first seq (0's low bits).
        CHECK(!link.receiver.adopt(0, 0, wire::kWindowBaseBits));
        CHECK(link.receiver.next() == next);
        bool answered = false;
        CHECK(link.turn({.descriptor = false, .member = [](std::size_t) { return false; }},
                        &answered));
        CHECK(answered);
        CHECK(link.receiver.ack(RungCode{4}, wire::DriveAdvice::Hold).group == (next & 0x3F));
        CHECK(link.sender.base() == next);  // nothing retired
        // A real change to epoch 1 whose base has the same 13 bits: adopted two ahead.
        ArqReceiver receiver = link.receiver;
        CHECK(receiver.adopt(1, static_cast<std::uint16_t>((next + 2) & kBaseFieldMask),
                             wire::kWindowBaseBits));
        CHECK(receiver.next() == static_cast<std::uint16_t>(next + 2));
        CHECK(receiver.epoch() == 1);
        link.finish();
        CHECK(link.delivered());
    }
}

// A new epoch may start exactly at the receiver's next: the burst before it was heard whole and its
// ACK lost, so the sender re-cut everything it had sent (abandoned) from one past it.
ULTRA_TEST(aNewEpochMayStartAtNext) {
    for (const std::size_t start : kStarts) {
        Link link(bytesFor(start + 80));
        advance(link, start);
        CHECK(link.turn({.ack = false}));
        const auto next = static_cast<std::uint16_t>(start + kWide);
        CHECK(link.receiver.next() == next);
        CHECK(link.sender.recut(5, kNarrow));
        CHECK(link.sender.origin() == next);
        CHECK(link.turn(clean()));
        CHECK(link.receiver.epoch() == 1);
        CHECK(link.sender.openEpochs() == 1);
        link.finish();
        CHECK(link.delivered());
    }
}

// Two empty ACKs with group 13: under epoch 0 it says epoch 0 is complete (its last legal next),
// and confirms nothing; under epoch 1 it confirms the re-cut.
ULTRA_TEST(onlyAnAckNamingTheNewEpochConfirmsIt) {
    Link link(bytesFor(80));
    CHECK(link.turn({.ack = false}));  // 0..12 heard, the ACK lost
    CHECK(link.sender.recut(5, kNarrow));
    (void)link.sender.nextBurst();
    CHECK(link.sender.onAck({.type = wire::AckType::Ack,
                             .group = 13,
                             .frame_mask = 0,
                             .rung = RungCode{4},
                             .drive = wire::DriveAdvice::Hold,
                             .move_epoch = 0}));
    CHECK(link.sender.openEpochs() == 2);
    CHECK(link.sender.base() == 13);
    // Group 14 under epoch 0 names a next past its last sent: refused.
    (void)link.sender.nextBurst();
    CHECK(!link.sender.onAck({.type = wire::AckType::Ack,
                              .group = 14,
                              .frame_mask = 0,
                              .rung = RungCode{4},
                              .drive = wire::DriveAdvice::Hold,
                              .move_epoch = 0}));
    link.sender.onNoAck();
    (void)link.sender.nextBurst();
    CHECK(link.sender.onAck({.type = wire::AckType::Ack,
                             .group = 13,
                             .frame_mask = 0,
                             .rung = RungCode{4},
                             .drive = wire::DriveAdvice::Hold,
                             .move_epoch = 1}));
    CHECK(link.sender.openEpochs() == 1);
    CHECK(link.sender.epoch() == 1);
}

// Codex on e8a0113b: epoch 0 as 0-12 with its ACK lost, epoch 1 from 13 with its descriptor lost
// and one, then several, members decoded. They are staged: the ACK stays at 13 under epoch 0, the
// retry's descriptor is adopted at 13, and the stream completes exactly; across the wrap too.
namespace {

// Epoch 0's frames up to `start` + 13 sent and its last ACK lost, epoch 1 re-cut from there with
// its descriptor lost and the first `heard` members decoded, then the retry with its descriptor.
void stageThenAdopt(std::size_t start, std::size_t heard) {
    Link link(bytesFor(start + 80));
    advance(link, start);
    const auto boundary = static_cast<std::uint16_t>(start + kWide);
    CHECK(link.turn({.ack = false}));
    CHECK(link.sender.recut(5, kNarrow));
    bool answered = false;
    CHECK(link.turn(
        {.descriptor = false, .member = [heard](std::size_t slot) { return slot < heard; }},
        &answered));
    CHECK(answered);
    CHECK(link.receiver.next() == boundary);
    CHECK(link.receiver.epoch() == 0);
    const wire::AckWord word = link.receiver.ack(RungCode{4}, wire::DriveAdvice::Hold);
    CHECK(word.move_epoch == 0 && word.group == (boundary & 0x3F) && word.frame_mask == 0);
    CHECK(link.sender.base() == boundary);
    CHECK(link.sender.openEpochs() == 2);
    // The retry's descriptor: adopted at 13, the staged members placed.
    CHECK(link.turn({.member = [](std::size_t) { return false; }}));
    CHECK(link.receiver.epoch() == 1);
    CHECK(link.receiver.next() == static_cast<std::uint16_t>(boundary + heard));
    link.finish();
    CHECK(link.delivered());
}

}  // namespace

ULTRA_TEST(membersOfAnUnadoptedEpochAreStagedNotDelivered) {
    for (const std::size_t start : kStarts)
        for (const std::size_t heard : {std::size_t{1}, std::size_t{4}})
            stageThenAdopt(start, heard);
}

// Staging holds one unadopted epoch: a member of another replaces it, and a member of the adopted
// epoch is received as ever.
ULTRA_TEST(stagingHoldsOneEpochAtATime) {
    ArqReceiver receiver;
    const StreamPiece piece{.offset = 0, .bytes = {1}};
    CHECK(receiver.receiveIn(1, 3, piece));
    CHECK(!receiver.receiveIn(1, 3, piece));  // a duplicate
    CHECK(receiver.receiveIn(2, 4, piece));   // replaces epoch 1's
    CHECK(receiver.adopt(1, 3, wire::kWindowBaseBits));
    CHECK(receiver.next() == 3);  // nothing of epoch 1 was kept
    CHECK(receiver.receiveIn(1, 3, piece));
    CHECK(receiver.next() == 4);
}

}  // namespace ultra::link
