#include "link/receipts.hpp"

#include <algorithm>

#include "wire/data_frame.hpp"

namespace ultra::link {

std::optional<ReceiptTracker> ReceiptTracker::make(std::span<const std::uint32_t> ends) {
    std::uint32_t previous = 0;
    for (const auto end : ends) {
        if (end <= previous || end > wire::kStreamLimit) return std::nullopt;
        previous = end;
    }
    return ReceiptTracker(ends);
}

std::span<const std::uint32_t> ReceiptTracker::acknowledge(
    std::span<const ArqSender::Interval> claims) & {
    for (const auto claim : claims)
        include(claim);
    const auto first = received_;
    while (received_ < ends_.size() && ends_[received_] <= prefix_)
        ++received_;
    return std::span<const std::uint32_t>(ends_).subspan(first, received_ - first);
}

// Two open epochs can claim overlapping bytes. Join everything the claim touches, including
// the run starting to its left. When the gap at the prefix closes, consume the joined run.
void ReceiptTracker::include(ArqSender::Interval claim) {
    auto start = claim.offset;
    if (claim.length == 0 || start >= wire::kStreamLimit ||
        claim.length > wire::kStreamLimit - start)
        return;
    auto end = start + claim.length;
    if (end <= prefix_) return;
    auto first = std::ranges::lower_bound(ahead_, start, {}, &Run::end);
    auto next = first;
    while (next != ahead_.end() && next->start <= end) {
        start = std::min(start, next->start);
        end = std::max(end, next->end);
        ++next;
    }
    if (start <= prefix_) {
        prefix_ = end;
    } else if (first == next) {
        ahead_.insert(first, Run{start, end});
        return;
    } else {
        *first = Run{start, end};
        ++first;
    }
    ahead_.erase(first, next);
}

}  // namespace ultra::link
