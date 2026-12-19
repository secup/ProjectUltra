// Receipt boundaries belong to the encoded stream. A held suffix, a frame retired by
// adoption and a Close with a complete mask must not turn a missing prefix into a receipt.

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <set>
#include <span>
#include <utility>
#include <vector>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/receipts.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"
#include "wire/data_frame.hpp"
#include "wire/field_widths.hpp"

namespace ultra::link {
namespace {

using Interval = ArqSender::Interval;

std::span<const std::uint32_t> answer(ArqSender& sender, const ArqReceiver& receiver,
                                      ReceiptTracker& tracker) {
    const bool used = sender.onAck(receiver.ack(kNoRung, wire::DriveAdvice::Hold));
    CHECK(used);
    if (!used) return {};
    return tracker.acknowledge(sender.newlyReleased());
}

void queueBytes(ArqSender& sender, std::size_t bytes, std::size_t capacity = 8) {
    const std::vector<std::uint8_t> stream(bytes);
    for (auto& piece : cutRun(0, stream, capacity))
        sender.push(std::move(piece));
}

// The sender releases in seq order. At adoption the receiver drains its held
// slots in ring order. Compare individual ranges, including their multiplicity.
void checkRelease(const ArqSender& sender, ArqReceiver& receiver) {
    std::multiset<std::pair<std::uint32_t, std::size_t>> released;
    std::multiset<std::pair<std::uint32_t, std::size_t>> delivered;
    for (const auto& range : sender.newlyReleased())
        released.emplace(range.offset, range.length);
    for (const auto& piece : receiver.takeDelivered())
        delivered.emplace(piece.offset, piece.bytes.size());
    CHECK(released == delivered);
}

// Take a copy at the gap. The R4 descriptor alone retires seqs 3 and 4 without
// claiming them. It releases held seq 5 even if the recut copy in seq 6 is lost.
void checkGapAdoption(ArqSender tx, ArqReceiver rx, ReceiptTracker tracker) {
    CHECK(tx.recut(152, 1));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{6}));
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    CHECK(std::ranges::equal(answer(tx, rx, tracker), std::array{180U}));
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().size() == 1);
    checkRelease(tx, rx);
    CHECK(tx.owes(6) && tracker.prefix() == 180 && tracker.received() == 2);
}

}  // namespace

ULTRA_TEST(receiptsNeedIncreasingEndsInsideTheStream) {
    CHECK(!ReceiptTracker::make(std::array{0U}));
    CHECK(!ReceiptTracker::make(std::array{8U, 8U}));
    CHECK(!ReceiptTracker::make(std::array{19U, 18U}));
    CHECK(!ReceiptTracker::make(std::array{wire::kStreamLimit + 1U}));
    auto none = ReceiptTracker::make({});
    CHECK(none.has_value());
    if (!none) return;
    CHECK(none->acknowledge({}).empty());
    CHECK(none->acknowledge(std::array{Interval{0, 8}}).empty());
    CHECK(none->prefix() == 8 && none->received() == 0);
}

ULTRA_TEST(anEmptyItemsReceiptStillNeedsItsHeader) {
    constexpr auto kLimit = wire::kStreamLimit;
    constexpr auto kMax = std::numeric_limits<std::uint32_t>::max();
    auto tracker = ReceiptTracker::make(std::array{8U, kLimit});
    CHECK(tracker.has_value());
    if (!tracker) return;
    const std::array invalid{Interval{0, 0}, Interval{0, kMax}, Interval{kMax, 2},
                             Interval{kLimit - 1, 2}};
    CHECK(tracker->acknowledge(invalid).empty());
    CHECK(tracker->prefix() == 0);
    CHECK(tracker->acknowledge(std::array{Interval{0, 7}}).empty());
    const auto first = tracker->acknowledge(std::array{Interval{7, 1}});
    CHECK(std::ranges::equal(first, std::array{8U}));
    CHECK(tracker->acknowledge(std::array{Interval{8, kLimit - 9}}).empty());
    const auto last = tracker->acknowledge(std::array{Interval{kLimit - 1, 1}});
    CHECK(std::ranges::equal(last, std::array{kLimit}));
    CHECK(std::ranges::equal(first, std::array{8U}));
    CHECK(tracker->prefix() == kLimit && tracker->received() == 2);
}

ULTRA_TEST(aBridgingClaimReleasesAllCoveredItemsInOrderOnce) {
    std::array ends{8U, 17U, 26U, 36U};
    auto tracker = ReceiptTracker::make(ends);
    CHECK(tracker.has_value());
    if (!tracker) return;
    ends.fill(0);  // the tracker owns its boundaries
    const std::array scattered{Interval{22, 10}, Interval{0, 5},  Interval{9, 10},
                               Interval{12, 2},  Interval{16, 6}, Interval{1, 3}};
    CHECK(tracker->acknowledge(scattered).empty());
    CHECK(tracker->prefix() == 5);
    const auto released = tracker->acknowledge(std::array{Interval{3, 6}});
    CHECK(std::ranges::equal(released, std::array{8U, 17U, 26U}));
    CHECK(tracker->prefix() == 32 && tracker->received() == 3);
    CHECK(tracker->acknowledge(scattered).empty());
    CHECK(std::ranges::equal(tracker->acknowledge(std::array{Interval{24, 12}}), std::array{36U}));
    CHECK(tracker->acknowledge(std::array{Interval{0, 36}}).empty());
    CHECK(tracker->prefix() == 36 && tracker->received() == 4);
}

// Check every arrival order against one flag per byte. The claims include adjacency,
// overlap and a second claim for bytes wholly inside another.
ULTRA_TEST(receiptsMatchByteCoverageAtEveryStepInEveryArrivalOrder) {
    constexpr std::array kEnds{8U, 16U, 24U, 32U};
    constexpr std::array kClaims{Interval{0, 7},  Interval{7, 6},  Interval{12, 8},
                                 Interval{16, 2}, Interval{19, 5}, Interval{24, 8}};
    std::array order{0U, 1U, 2U, 3U, 4U, 5U};
    do {
        auto tracker = ReceiptTracker::make(kEnds);
        CHECK(tracker.has_value());
        if (!tracker) return;
        std::array<bool, 32> covered{};
        std::size_t received = 0;
        for (const auto i : order) {
            const auto claim = kClaims[i];
            for (std::size_t j = 0; j < claim.length; ++j)
                covered[claim.offset + j] = true;
            const auto prefix =
                static_cast<std::size_t>(std::ranges::find(covered, false) - covered.begin());
            const auto count = prefix / 8;
            const auto expected = std::span(kEnds).subspan(received, count - received);
            CHECK(std::ranges::equal(tracker->acknowledge(std::array{claim}), expected));
            CHECK(tracker->prefix() == prefix && tracker->received() == count);
            received = count;
        }
    } while (std::ranges::next_permutation(order).found);
}

// Selectively acknowledge the last two pieces, then re-cut only the missing [8, 16).
// The new descriptor retires seq 1 without a byte. Seq 5 fills the back half of the hole,
// and only seq 4 finally joins it to the suffix held under the original seqs.
ULTRA_TEST(receiptsKeepTheHeldSuffixAcrossAdoptionAndARecut) {
    auto tracker = ReceiptTracker::make(std::array{8U, 16U, 24U, 32U});
    CHECK(tracker.has_value());
    if (!tracker) return;
    ArqSender tx(4);
    ArqReceiver rx;
    queueBytes(tx, 32);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1, 2, 3}));
    CHECK(rx.receive(0, tx.piece(0)));
    CHECK(rx.receive(2, tx.piece(2)));
    CHECK(rx.receive(3, tx.piece(3)));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{8U}));
    CHECK(tx.newlyAcked().size() == 3 && tx.newlyReleased().size() == 1);
    checkRelease(tx, rx);
    CHECK(tracker->prefix() == 8);
    CHECK(tx.recut(4, 2));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{4, 5}));
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    CHECK(answer(tx, rx, *tracker).empty());
    CHECK(tx.base() == 4 && tx.newlyAcked().empty() && tracker->prefix() == 8);
    CHECK(tx.newlyReleased().size() == 2);
    checkRelease(tx, rx);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{4, 5}));
    CHECK(rx.receiveIn(tx.epoch(), 5, tx.piece(5)));
    CHECK(answer(tx, rx, *tracker).empty());
    CHECK(tx.newlyAcked().size() == 1 && tx.newlyReleased().empty());
    checkRelease(tx, rx);
    CHECK(tracker->prefix() == 8 && tracker->received() == 1);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{4, 4}));
    CHECK(rx.receiveIn(tx.epoch(), 4, tx.piece(4)));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{16U, 24U, 32U}));
    checkRelease(tx, rx);
    CHECK(tx.done() && tracker->prefix() == 32 && tracker->received() == 4);
}

// R4 holds 152 stream bytes per frame. A delayed cumulative ACK of seq 0
// overlaps the R3 re-cut. Its 50-byte frames leave the only new bytes in seq 5.
// A mask can prove the receiver holds them before its assembler has seen them.
ULTRA_TEST(aMaskedSuffixBehindRecutDuplicatesCannotCompleteAnItem) {
    // The short caller's 18 bytes and a 28-byte message precede the last item.
    auto tracker = ReceiptTracker::make(std::array{46U, 180U});
    CHECK(tracker.has_value());
    if (!tracker) return;
    ArqSender tx(2);
    ArqReceiver rx;
    queueBytes(tx, 180, 152);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1}));
    CHECK(rx.receive(0, tx.piece(0)));
    tx.onNoAck();
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1}));
    tx.onNoAck();
    CHECK(tx.recut(50, 6));
    const std::vector<std::uint16_t> recut{2, 3, 4, 5, 2, 3};
    CHECK(tx.nextBurst() == recut);
    CHECK(rx.receiveIn(tx.epoch(), 5, tx.piece(5)));  // staged without the rebase
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{46U}));
    CHECK(tracker->prefix() == 152 && tx.openEpochs() == 2);
    checkRelease(tx, rx);

    CHECK(tx.nextBurst() == recut);
    CHECK(rx.adopt(tx.epoch(), tx.origin(), 16));
    CHECK(rx.receiveIn(tx.epoch(), 2, tx.piece(2)));
    const auto gap = rx.ack(kNoRung, wire::DriveAdvice::Hold);
    CHECK(gap.group == 3 && gap.frame_mask == 4);  // seq 5, beyond the hole at seqs 3 and 4
    CHECK(answer(tx, rx, *tracker).empty());
    CHECK(tx.newlyAcked().size() == 2 && tx.newlyAcked().back().offset == 150 &&
          tx.newlyAcked().back().length == 30);
    CHECK(tracker->prefix() == 152 && tracker->received() == 1);
    checkRelease(tx, rx);
    checkGapAdoption(tx, rx, *tracker);

    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{3, 4, 3, 4, 3, 4}));
    CHECK(rx.receiveIn(tx.epoch(), 3, tx.piece(3)));
    CHECK(rx.receiveIn(tx.epoch(), 4, tx.piece(4)));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{180U}));
    CHECK(tx.newlyAcked().size() == 2 && tx.newlyReleased().size() == 3);
    checkRelease(tx, rx);
    CHECK(tx.done() && tracker->prefix() == 180 && tracker->received() == 2);
}

// A delayed ACK in the first epoch is a real claim. The sender already re-cut those
// bytes, so the receiver can acknowledge them again in the next epoch under new seqs.
ULTRA_TEST(twoEpochsClaimingTheSameBytesGiveOneReceipt) {
    auto tracker = ReceiptTracker::make(std::array{8U, 16U});
    CHECK(tracker.has_value());
    if (!tracker) return;
    ArqSender tx(2);
    ArqReceiver rx;
    queueBytes(tx, 16);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0, 1}));
    CHECK(rx.receive(0, tx.piece(0)));
    tx.onNoAck();
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    CHECK(tracker->acknowledge(tx.newlyReleased()).empty());
    CHECK(tx.recut(4, 4));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{2, 3, 4, 5}));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{8U}));
    CHECK(tx.openEpochs() == 2);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{2, 3, 4, 5}));
    CHECK(rx.adopt(tx.epoch(), tx.origin(), wire::kWindowBaseBits));
    CHECK(rx.receiveIn(tx.epoch(), 2, tx.piece(2)));
    CHECK(rx.receiveIn(tx.epoch(), 3, tx.piece(3)));
    CHECK(answer(tx, rx, *tracker).empty());
    CHECK(tx.newlyAcked().size() == 2 && tracker->prefix() == 8);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{4, 5, 4, 5}));
    CHECK(rx.receiveIn(tx.epoch(), 4, tx.piece(4)));
    CHECK(rx.receiveIn(tx.epoch(), 5, tx.piece(5)));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{16U}));
    CHECK(tx.done() && tracker->received() == 2);
}

ULTRA_TEST(aCloseWithACompleteGroupClaimsNoMoreBytes) {
    auto tracker = ReceiptTracker::make(std::array{8U, 16U});
    CHECK(tracker.has_value());
    if (!tracker) return;
    ArqSender tx(1);
    ArqReceiver rx;
    queueBytes(tx, 16);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{0}));
    CHECK(rx.receive(0, tx.piece(0)));
    CHECK(std::ranges::equal(answer(tx, rx, *tracker), std::array{8U}));
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{1}));
    CHECK(rx.receive(1, tx.piece(1)));
    auto close = rx.ack(kNoRung, wire::DriveAdvice::Hold);
    close.type = wire::AckType::Close;
    CHECK(close.group == 2 && !tx.onAck(close));
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    CHECK(tracker->acknowledge(tx.newlyReleased()).empty());
    CHECK(!tx.done() && tracker->prefix() == 8 && tracker->received() == 1);
}

ULTRA_TEST(aDuplicateMissOrRefusedAnswerCannotReplayARelease) {
    auto tracker = ReceiptTracker::make(std::array{8U, 16U, 24U, 32U});
    CHECK(tracker.has_value());
    if (!tracker) return;
    ArqSender tx(1);
    ArqReceiver rx;
    queueBytes(tx, 32);
    const auto deliver = [&tx, &rx, &receipts = *tracker](std::uint16_t seq) {
        CHECK((tx.nextBurst() == std::vector<std::uint16_t>{seq}));
        CHECK(rx.receive(seq, tx.piece(seq)));
        CHECK(answer(tx, rx, receipts).size() == 1);
        checkRelease(tx, rx);
    };
    deliver(0);
    CHECK(!tx.onAck(rx.ack(kNoRung, wire::DriveAdvice::Hold)));  // closed window
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{1}));
    CHECK(answer(tx, rx, *tracker).empty());  // same word in a live window
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    deliver(1);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{2}));
    tx.onNoAck();
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    deliver(2);
    CHECK((tx.nextBurst() == std::vector<std::uint16_t>{3}));
    auto refused = rx.ack(kNoRung, wire::DriveAdvice::Hold);
    refused.frame_mask = 1;  // bit zero claims the next missing seq
    CHECK(!tx.onAck(refused));
    CHECK(tx.newlyAcked().empty() && tx.newlyReleased().empty());
    CHECK(tracker->prefix() == 24 && tracker->received() == 3);
}

}  // namespace ultra::link
