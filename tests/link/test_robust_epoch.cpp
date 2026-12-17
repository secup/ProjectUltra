// A robust epoch is announced by its first frame (link.md, The receiver adopts a re-cut): a robust
// burst has no descriptor, so after a re-cut into a robust rung (a crossing down) the epoch's first
// frame carries epoch_rebase on every send, and the receiver adopts the epoch at that frame's own
// seq, all 16 bits (the engine's DataSender and DataReceiver). Codex on #328: that frame lost,
// the later ones are staged and nothing is delivered or acknowledged in the new epoch; its resend
// adopts the epoch and places them, each byte once; again across the 16-bit seq wrap.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

namespace {

constexpr std::size_t kWindow = 13;
constexpr std::size_t kCapacity = 8;
constexpr std::size_t kRobustCapacity = 5;  // the re-cut's block
constexpr std::size_t kRobustWindow = 6;

struct RobustLink {
    ArqSender sender{kWindow};
    ArqReceiver receiver;
    FileAssembler file;
    std::vector<std::uint8_t> data;

    explicit RobustLink(std::size_t bytes) : data(bytes) {
        for (std::size_t i = 0; i < bytes; ++i)
            data[i] = static_cast<std::uint8_t>((i * 11U + 5U) & 0xFFU);
        for (StreamPiece& piece : cutFile(data, kCapacity))
            sender.push(std::move(piece));
    }

    // One burst: each slot `heard` reaches the receiver, the epoch's first frame adopting its
    // epoch at its own seq (its epoch_rebase); `acked`: its ACK reaches the sender.
    template <typename Heard>
    void turn(Heard heard, bool acked = true) {
        const std::vector<std::uint16_t> burst = sender.nextBurst();
        CHECK(!burst.empty());
        const std::uint8_t epoch = sender.epoch();
        for (std::size_t slot = 0; slot < burst.size(); ++slot) {
            if (!heard(slot)) continue;
            if (burst[slot] == sender.origin()) (void)receiver.adopt(epoch, burst[slot], 16);
            (void)receiver.receiveIn(epoch, burst[slot], sender.piece(burst[slot]));
        }
        for (const StreamPiece& piece : receiver.takeDelivered())
            file.add(piece.offset, piece.bytes);
        if (!acked || !sender.onAck(receiver.ack(kNoRung, wire::DriveAdvice::Hold)))
            sender.onNoAck();
    }
};

bool all(std::size_t /*slot*/) {
    return true;
}

}  // namespace

ULTRA_TEST(aRobustEpochIsAdoptedFromItsFirstFrame) {
    for (const std::size_t start : {std::size_t{0}, std::size_t{65520}, std::size_t{65533}}) {
        RobustLink link((start + 300) * kCapacity - kFileHeaderBytes);
        while (link.sender.base() != static_cast<std::uint16_t>(start / kWindow * kWindow))
            link.turn(all);
        const std::uint16_t boundary = static_cast<std::uint16_t>(link.sender.base() + kWindow);
        link.turn(all, false);  // the last OFDM burst's ACK lost
        CHECK(link.sender.recut(kRobustCapacity, kRobustWindow));
        CHECK(link.sender.origin() == boundary);
        // The robust epoch's first frame lost: the rest are staged, nothing moves.
        link.turn([](std::size_t slot) { return slot != 0; });
        CHECK(link.receiver.epoch() == 0 && link.receiver.next() == boundary);
        const wire::AckWord word = link.receiver.ack(kNoRung, wire::DriveAdvice::Hold);
        CHECK(word.move_epoch == 0 && word.frame_mask == 0);
        // Its resend adopts the epoch at its seq and places the staged frames.
        link.turn(all);
        CHECK(link.receiver.epoch() == link.sender.epoch());
        CHECK(link.receiver.next() == static_cast<std::uint16_t>(boundary + kRobustWindow));
        for (int i = 0; i < 100000 && !link.sender.done() && !link.sender.failed(); ++i)
            link.turn(all);
        CHECK(link.file.status() == FileAssembler::Status::Complete);
        CHECK(std::equal(link.data.begin(), link.data.end(), link.file.file().begin(),
                         link.file.file().end()));
    }
}

}  // namespace ultra::link
