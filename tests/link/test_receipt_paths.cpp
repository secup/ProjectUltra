// A delivery receipt cannot precede release to the stream assembler. Exercise
// old-epoch replies and overlapping pieces against the receiver's actual bytes.
#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <utility>

#include "base/rung.hpp"
#include "check.hpp"
#include "link/arq.hpp"
#include "link/receipts.hpp"
#include "link/stream_piece.hpp"
#include "wire/ack_word.hpp"
#include "wire/field_widths.hpp"

namespace ultra::link {
namespace {

constexpr std::array kEnds{46U, 152U, 180U};
constexpr unsigned kFirstMasks = 1U << 2;  // two 152-byte pieces
constexpr unsigned kRecutMasks = 1U << 4;  // four 50-byte pieces
constexpr unsigned kAnswers = 2;           // the reply is heard or lost

class ReceiptPath {
   public:
    explicit ReceiptPath(ReceiptTracker tracker) : tracker_(std::move(tracker)) {
        for (std::size_t i = 0; i < bytes_.size(); ++i)
            bytes_[i] = static_cast<std::uint8_t>(i);
        for (auto& piece : cutRun(0, bytes_, 152))
            sender_.push(std::move(piece));
    }

    void run(unsigned initial, unsigned first, unsigned second, bool recut_again) {
        // The opening reply and its retry are lost. Enumerate the distinct
        // pieces held at that point, regardless of which copy got through.
        turn(initial, false);
        turn(0, false);
        CHECK(sender_.recut(50, 4));
        turn(first % kRecutMasks, first >= kRecutMasks);
        turn(second % kRecutMasks, second >= kRecutMasks);
        if (!finished() && recut_again) {
            CHECK(sender_.recut(152, 4));
            // A descriptor alone can drain the old window.
            CHECK(receiver_.adopt(sender_.epoch(), sender_.origin(), wire::kWindowBaseBits));
            turn(0, true);
        }
        turn(kRecutMasks - 1, true);  // a clean final turn if anything remains
        CHECK(finished() && tracker_.received() == kEnds.size());
        CHECK(std::ranges::all_of(delivered_, [](bool b) { return b; }));
    }

   private:
    bool finished() const { return tracker_.prefix() == bytes_.size(); }

    void turn(unsigned mask, bool heard) {
        if (finished()) return;
        const auto seqs = sender_.nextBurst();
        CHECK(!seqs.empty());
        for (const auto seq : seqs) {
            const auto bit = static_cast<std::uint16_t>(seq - sender_.origin());
            CHECK(bit < 4);
            if (bit >= 4 || !(mask & (1U << bit))) continue;
            // Without a descriptor only the new origin proves the re-cut.
            if (bit == 0 && sender_.epoch() != receiver_.epoch())
                CHECK(receiver_.adopt(sender_.epoch(), seq, 16));
            (void)receiver_.receiveIn(sender_.epoch(), seq, sender_.piece(seq));
        }
        for (const auto& piece : receiver_.takeDelivered()) {
            for (std::size_t i = 0; i < piece.bytes.size(); ++i) {
                CHECK(bytes_.at(piece.offset + i) == piece.bytes[i]);
                delivered_.at(piece.offset + i) = true;
            }
        }
        if (heard)
            CHECK(sender_.onAck(receiver_.ack(kNoRung, wire::DriveAdvice::Hold)));
        else
            sender_.onNoAck();
        const auto prior = tracker_.received();
        const auto ends = tracker_.acknowledge(sender_.newlyReleased());
        CHECK(std::ranges::equal(ends, std::span(kEnds).subspan(prior, ends.size())));
        const auto hole = std::ranges::find(delivered_, false);
        CHECK(tracker_.prefix() <= static_cast<std::size_t>(hole - delivered_.begin()));
        CHECK(!sender_.done() || finished());
        CHECK(!sender_.failed());
    }

    ArqSender sender_{2};
    ArqReceiver receiver_;
    ReceiptTracker tracker_;
    std::array<std::uint8_t, kEnds.back()> bytes_{};
    std::array<bool, kEnds.back()> delivered_{};
};

}  // namespace

ULTRA_TEST(receiptsStayBehindTheReceiversFirstHoleAcrossRecuts) {
    const auto empty = ReceiptTracker::make(kEnds);
    CHECK(empty.has_value());
    if (!empty) return;
    for (unsigned initial = 0; initial < kFirstMasks; ++initial)
        for (unsigned first = 0; first < kRecutMasks * kAnswers; ++first)
            for (unsigned second = 0; second < kRecutMasks * kAnswers; ++second) {
                ReceiptPath(*empty).run(initial, first, second, false);
                ReceiptPath(*empty).run(initial, first, second, true);
            }
}

}  // namespace ultra::link
