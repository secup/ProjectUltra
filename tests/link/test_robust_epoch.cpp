// An epoch is announced by any frame near its start (link.md, The receiver adopts a re-cut): each
// carries its distance from the epoch's first seq, and the receiver adopts the epoch at the seq
// they name, all 16 bits (the engine's DataSender and DataReceiver). A robust burst has no
// descriptor and an OFDM one may lose it. The first frame lost, the later ones are held and
// acknowledged in the new epoch, nothing is delivered past the hole, and its resend places each
// byte once; again across the 16-bit seq wrap.

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/file_fixture.hpp"
#include "link/file_stream.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"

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

    explicit RobustLink(std::size_t bytes) : data(link_fixture::noiseFile(bytes)) {
        for (StreamPiece& piece : link_fixture::piecesOf(data, kCapacity))
            sender.push(std::move(piece));
    }

    // One burst: each slot `heard` reaches the receiver and adopts its epoch at the seq it
    // names; `acked`: its ACK reaches the sender.
    template <typename Heard>
    void turn(Heard heard, bool acked = true) {
        const std::vector<std::uint16_t> burst = sender.nextBurst();
        CHECK(!burst.empty());
        const std::uint8_t epoch = sender.epoch();
        for (std::size_t slot = 0; slot < burst.size(); ++slot) {
            if (!heard(slot)) continue;
            const std::uint8_t distance = wire::fromOrigin(burst[slot], sender.origin());
            CHECK(receiver.belongs(epoch, burst[slot], distance));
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

ULTRA_TEST(anEpochIsAdoptedFromAnyFrameNearItsStart) {
    for (const std::size_t start : {std::size_t{0}, std::size_t{65520}, std::size_t{65533}}) {
        RobustLink link((start + 300) * kCapacity - kFileHeaderBytes);
        while (link.sender.base() != static_cast<std::uint16_t>(start / kWindow * kWindow))
            link.turn(all);
        const std::uint16_t boundary = static_cast<std::uint16_t>(link.sender.base() + kWindow);
        link.turn(all, false);  // the last OFDM burst's ACK lost
        CHECK(link.sender.recut(kRobustCapacity, kRobustWindow));
        CHECK(link.sender.origin() == boundary);
        // The epoch's first frame lost: the rest name its start and are held past the hole.
        link.turn([](std::size_t slot) { return slot != 0; });
        CHECK(link.receiver.epoch() == link.sender.epoch() && link.receiver.next() == boundary);
        const wire::AckWord word = link.receiver.ack(kNoRung, wire::DriveAdvice::Hold);
        CHECK(word.move_epoch == link.sender.epoch() && word.frame_mask == 0b111110);
        // Its resend fills the hole.
        link.turn(all);
        CHECK(static_cast<std::uint16_t>(link.receiver.next() - boundary) >= kRobustWindow);
        for (int i = 0; i < 100000 && !link.sender.done() && !link.sender.failed(); ++i)
            link.turn(all);
        CHECK(link.file.status() == FileAssembler::Status::Complete);
        CHECK(std::equal(link.data.begin(), link.data.end(), link.file.file().begin(),
                         link.file.file().end()));
    }
}

// What no frame of the sender's can say is refused, across the seq wrap too: another start for the
// epoch held, an epoch left behind, a later one where it cannot have sent yet. A frame waiting for
// a later epoch stays, and that epoch's first burst places it.
ULTRA_TEST(aFrameThatContradictsTheStreamDoesNotBelong) {
    constexpr std::uint16_t kOrigin = 65534;
    constexpr std::uint8_t kFar = wire::kFarFromOrigin;
    const auto at = [](int distance) { return static_cast<std::uint16_t>(kOrigin + distance); };
    ArqReceiver receiver;
    for (std::uint16_t seq = 0; seq != kOrigin; ++seq)
        CHECK(receiver.receiveIn(0, seq, {.offset = 0, .bytes = {}}));
    CHECK(receiver.belongs(1, at(0), 0) && receiver.epoch() == 1);
    CHECK(receiver.belongs(1, at(30), 30) && !receiver.belongs(1, at(30), kFar));
    CHECK(receiver.belongs(1, at(31), kFar));
    CHECK(receiver.atOrigin());
    for (const int distance : {-1, 0, 30, 63})
        CHECK(!receiver.belongs(2, at(distance), kFar));
    for (const int distance : {31, 62})
        CHECK(receiver.belongs(2, at(distance), kFar));
    CHECK(!receiver.belongs(0, at(-1), 1));
    CHECK(receiver.receiveIn(2, at(31), {.offset = 0, .bytes = {}}));
    (void)receiver.takeAccepted();
    CHECK(receiver.belongs(2, at(1), 1) && receiver.epoch() == 2);
    const auto placed = receiver.takeAccepted();
    CHECK(placed.size() == 1 && placed.front().seq == at(31));
    CHECK(!receiver.belongs(2, at(1), 0) && !receiver.atOrigin());
}

}  // namespace ultra::link
