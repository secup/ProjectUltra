// What the receiver's ARQ reports as accepted (ArqReceiver::takeAccepted, the call trace's
// Accepted): each frame once, when it is first held, in order or ahead of a gap, so that what an
// ACK claims can be checked against it; a duplicate is nothing new, and a staged frame is accepted
// only when its epoch is adopted.

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"

namespace ultra::link {

namespace {

StreamPiece pieceAt(std::uint32_t offset, std::size_t length) {
    return {.offset = offset, .bytes = std::vector<std::uint8_t>(length, 7)};
}

bool sameAccepted(const ArqReceiver::Accepted& a, std::uint8_t epoch, std::uint16_t seq,
                  std::uint32_t offset, std::uint32_t length) {
    return a.epoch == epoch && a.seq == seq && a.offset == offset && a.length == length;
}

}  // namespace

// A frame ahead of a gap is accepted when held, though nothing is delivered yet: the ACK's mask
// claims it. The gap's frame then fills it, and a duplicate adds nothing.
ULTRA_TEST(aFrameAheadOfAGapIsAcceptedBeforeItIsDelivered) {
    ArqReceiver receiver;
    CHECK(receiver.receive(1, pieceAt(10, 10)));
    std::vector<ArqReceiver::Accepted> accepted = receiver.takeAccepted();
    CHECK(accepted.size() == 1 && sameAccepted(accepted[0], 0, 1, 10, 10));
    CHECK(receiver.takeDelivered().empty());
    CHECK(receiver.ack(RungCode{5}, wire::DriveAdvice::Hold).frame_mask == 0b10);
    CHECK(receiver.receive(0, pieceAt(0, 10)));
    accepted = receiver.takeAccepted();
    CHECK(accepted.size() == 1 && sameAccepted(accepted[0], 0, 0, 0, 10));
    CHECK(receiver.takeDelivered().size() == 2);
    CHECK(!receiver.receive(1, pieceAt(10, 10)));  // a duplicate
    CHECK(receiver.takeAccepted().empty());
}

// A member of an epoch not yet adopted is staged, not accepted: no ACK claims it. Its adoption
// accepts it under the new epoch.
ULTRA_TEST(aStagedFrameIsAcceptedOnlyAtItsAdoption) {
    ArqReceiver receiver;
    CHECK(receiver.receiveIn(1, 5, pieceAt(40, 8)));
    CHECK(receiver.takeAccepted().empty());
    CHECK(receiver.adopt(1, 5, wire::kWindowBaseBits));
    const std::vector<ArqReceiver::Accepted> accepted = receiver.takeAccepted();
    CHECK(accepted.size() == 1 && sameAccepted(accepted[0], 1, 5, 40, 8));
    CHECK(receiver.next() == 6);
}

// Reading empties it: each acceptance is reported once.
ULTRA_TEST(eachAcceptanceIsReportedOnce) {
    ArqReceiver receiver;
    CHECK(receiver.receive(0, pieceAt(0, 4)));
    CHECK(receiver.takeAccepted().size() == 1);
    CHECK(receiver.takeAccepted().empty());
}

}  // namespace ultra::link
