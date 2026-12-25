#include "link/item_search.hpp"

#include <algorithm>
#include <iterator>
#include <utility>

#include "link/callsign_item.hpp"
#include "link/item_metadata.hpp"
#include "link/item_record.hpp"

namespace ultra::link {

void ItemSearch::add(std::uint32_t offset, std::span<const std::uint8_t> bytes) {
    if (bytes.empty()) return;
    // The runs it overlaps or touches become one with it, the bytes held first winning.
    std::size_t start = offset;
    std::size_t end = offset + bytes.size();
    auto first = runs_.upper_bound(start);
    if (first != runs_.begin()) {
        const auto before = std::prev(first);
        if (before->first + before->second.size() >= start) first = before;
    }
    auto last = first;
    for (; last != runs_.end() && last->first <= end; ++last) {
        start = std::min(start, last->first);
        end = std::max(end, last->first + last->second.size());
    }
    std::vector<std::uint8_t> joined(end - start);
    std::ranges::copy(bytes, joined.begin() + static_cast<std::ptrdiff_t>(offset - start));
    for (auto run = first; run != last; ++run)
        std::ranges::copy(run->second,
                          joined.begin() + static_cast<std::ptrdiff_t>(run->first - start));
    runs_.erase(first, last);
    runs_.emplace(start, std::move(joined));
    changed_.insert(start);
}

std::vector<DeliveredItem> ItemSearch::take() {
    std::vector<DeliveredItem> found;
    for (const std::size_t start : std::exchange(changed_, {}))
        if (const auto run = runs_.find(start); run != runs_.end())
            search(start, run->second, found);
    return found;
}

// At a known boundary the head there is an item's: one still incomplete ends the search, so nothing
// inside a file is taken for an item of the stream. Elsewhere every byte is tried.
void ItemSearch::search(std::size_t start, std::span<const std::uint8_t> run,
                        std::vector<DeliveredItem>& found) {
    std::size_t at = 0;
    bool boundary = start == 0;
    if (boundary) {
        const std::optional<std::size_t> named = readCallsign(run);
        if (!named) return;
        at = *named;
    }
    while (at + kFileHeaderBytes <= run.size()) {
        if (const auto done = records_.find(start + at); done != records_.end()) {
            at = done->second - start;
            boundary = true;
            continue;
        }
        const auto rest = run.subspan(at);
        const std::optional<ItemHead> head = readItemHead(rest);
        const bool whole = head && head->size <= rest.size();
        if (boundary && head && !whole) return;
        // Eight zero bytes are an empty item's: only a boundary tells it from a file's zeros.
        boundary = whole && (boundary || head->size > head->header) &&
                   takeRecord(start + at, rest.first(head->size), *head, found);
        at += boundary ? head->size : 1;
    }
}

// Where the stream's first content item begins; none while the callsign item before it is partial.
std::optional<std::size_t> ItemSearch::readCallsign(std::span<const std::uint8_t> run) {
    if (callsign_) return kCallsignItemBytes;
    if (!matchesCallsignHead(run)) return 0;
    if (run.size() < kCallsignItemBytes) return std::nullopt;
    callsign_ = decodeCallsignItem(run.first<kCallsignItemBytes>(), sender_);
    return callsign_ ? kCallsignItemBytes : 0;
}

bool ItemSearch::takeRecord(std::size_t offset, std::span<const std::uint8_t> record,
                            const ItemHead& head, std::vector<DeliveredItem>& found) {
    if (!recordChecks(record, head)) return false;
    const std::size_t end = offset + record.size();
    if (head.metadata()) {
        std::optional<ItemMetadata> metadata = decodeMetadata(record.subspan(head.header));
        if (!metadata) return false;
        metadata_[end] = std::move(*metadata);
    } else {
        std::optional<std::vector<std::uint8_t>> bytes = openRecord(record, head, kMaxFileBytes);
        if (!bytes) return false;
        const auto described = metadata_.find(offset);
        found.push_back(
            {.metadata = described != metadata_.end() ? described->second : ItemMetadata{},
             .bytes = std::move(*bytes),
             .end = static_cast<std::uint32_t>(end)});
    }
    records_[offset] = end;
    return true;
}

std::size_t ItemSearch::heldBytes() const {
    std::size_t bytes = 0;
    for (const auto& [start, run] : runs_)
        bytes += run.size();
    return bytes;
}

std::size_t ItemSearch::holes() const {
    if (runs_.empty()) return 0;
    return runs_.size() - (runs_.begin()->first == 0 ? 1 : 0);
}

}  // namespace ultra::link
