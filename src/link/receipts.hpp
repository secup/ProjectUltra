#pragma once

// A transfer's receipts by encoded stream offset (docs/design/link.md, The receipt).
// Re-cutting changes the frame boundaries and seqs. The byte positions stay fixed.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "link/arq.hpp"

namespace ultra::link {

class ReceiptTracker {
   public:
    // Exclusive ends of the logical items in this transfer, headers included. The ends
    // are copied and must rise strictly from above zero through at most wire::kStreamLimit.
    // An empty list tracks the acknowledged prefix alone.
    static std::optional<ReceiptTracker> make(std::span<const std::uint32_t> ends);

    // Supply ArqSender::newlyReleased() after a usable ACK. Skip a miss or a Close.
    // Returns the newly received ends, once each, in order. The view borrows this tracker's
    // end list and remains valid across later ACKs. Ignore empty or out-of-stream intervals.
    std::span<const std::uint32_t> acknowledge(std::span<const ArqSender::Interval> claims) &;

    std::uint32_t prefix() const { return prefix_; }    // [0, prefix) is acknowledged
    std::size_t received() const { return received_; }  // item count through that prefix

   private:
    explicit ReceiptTracker(std::span<const std::uint32_t> ends)
        : ends_(ends.begin(), ends.end()) {}
    void include(ArqSender::Interval claim);

    std::vector<std::uint32_t> ends_;
    std::size_t received_ = 0;
    std::uint32_t prefix_ = 0;
    // Sorted, disjoint half-open runs, separated by gaps from the prefix and one another.
    struct Run {
        std::uint32_t start;
        std::uint32_t end;
    };
    std::vector<Run> ahead_;
};

}  // namespace ultra::link
