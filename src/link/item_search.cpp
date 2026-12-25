#include "link/item_search.hpp"

#include <algorithm>
#include <iterator>
#include <limits>
#include <utility>

#include "link/callsign_item.hpp"

namespace ultra::link {

namespace {

// Takes [from, to) out of a set of disjoint ranges.
void subtract(std::map<std::size_t, std::size_t>& ranges, std::size_t from, std::size_t to) {
    auto range = ranges.lower_bound(from);
    if (range != ranges.begin() && std::prev(range)->second > from) --range;
    while (range != ranges.end() && range->first < to) {
        const auto [first, last] = *range;
        range = ranges.erase(range);
        if (first < from) ranges.emplace(first, from);
        if (last > to) ranges.emplace(to, last);
    }
}

}  // namespace

std::size_t ItemSearch::Run::headsEnd() const {
    return bytes.size() < kFileHeaderBytes ? start : end() - kFileHeaderBytes + 1;
}

// `next` begins inside `run` or at its end. The bytes `run` holds win. The offsets neither had a
// whole header for are new to both, but for those of a record read already: the resend that joins
// them can bring its first bytes again.
void ItemSearch::join(Run& run, Run next) const {
    const std::size_t seam = run.headsEnd();
    const std::size_t tried_from = std::max(seam, next.start);
    const std::size_t tried_to = next.headsEnd();
    if (next.end() > run.end()) {
        const auto rest = next.from(run.end());
        run.bytes.insert(run.bytes.end(), rest.begin(), rest.end());
    }
    if (seam < std::min(tried_from, run.headsEnd()))
        run.untried.emplace(seam, std::min(tried_from, run.headsEnd()));
    subtract(next.untried, 0, tried_from);
    run.untried.merge(next.untried);
    const std::size_t after = std::max(tried_from, tried_to);
    if (after < run.headsEnd()) run.untried.emplace(after, run.headsEnd());
    for (auto& [end, waiting] : next.waiting)
        if (waiting.start >= tried_from) run.waiting.emplace(end, waiting);
    for (const auto& [start, record] : records_)
        subtract(run.untried, start, record.end);
    std::erase_if(run.waiting, [this](const auto& w) { return records_.contains(w.second.start); });
    run.grown = true;
}

void ItemSearch::add(std::uint32_t offset, std::span<const std::uint8_t> bytes) {
    if (bytes.empty()) return;
    Run added{.start = offset, .bytes = {bytes.begin(), bytes.end()}};
    if (added.headsEnd() > added.start) added.untried.emplace(added.start, added.headsEnd());
    auto first = runs_.upper_bound(offset);
    if (first != runs_.begin() && std::prev(first)->second.end() >= offset) {
        --first;
        join(first->second, std::move(added));
    } else {
        first = runs_.emplace_hint(first, offset, std::move(added));
    }
    for (auto next = std::next(first); next != runs_.end() && next->first <= first->second.end();
         next = runs_.erase(next))
        join(first->second, std::move(next->second));
}

std::vector<FoundItem> ItemSearch::take() {
    std::vector<FoundItem> found;
    for (auto& [start, run] : runs_)
        if (std::exchange(run.grown, false)) search(run, found);
    return found;
}

std::vector<DescribedItem> ItemSearch::takeDescribed() {
    return std::exchange(described_, {});
}

// A head at a known boundary is an item's. While its record is not whole the search stops there,
// so that nothing inside a file is taken for an item of the stream.
void ItemSearch::search(Run& run, std::vector<FoundItem>& found) {
    takeWaiting(run, found);
    while (!run.untried.empty()) {
        const std::size_t at = run.untried.begin()->first;
        const Tried tried = tryAt(run, at, found);
        if (tried == Tried::Incomplete) return;
        if (tried == Tried::NoItem) subtract(run.untried, at, at + 1);
    }
}

// The first boundary whose record is not whole: what lies behind it is that record's.
std::size_t ItemSearch::believedUntil(const Run& run) const {
    for (auto at = boundaries_.lower_bound(run.start);
         at != boundaries_.end() && *at < run.headsEnd(); ++at) {
        if (records_.contains(*at)) continue;
        const std::optional<ItemHead> head = readItemHead(run.from(*at));
        if (head && *at + head->size > run.end()) return *at;
    }
    return std::numeric_limits<std::size_t>::max();
}

// The heads whose records the run now reaches, the outer ones first: one that is an item drops
// those inside it.
void ItemSearch::takeWaiting(Run& run, std::vector<FoundItem>& found) {
    const std::size_t believed = believedUntil(run);
    std::map<std::size_t, Waiting> whole;
    const auto reached = run.waiting.upper_bound(run.end());
    for (auto at = run.waiting.begin(); at != reached;) {
        if (at->second.start >= believed) {
            ++at;
            continue;
        }
        whole.emplace(at->second.start, at->second);
        at = run.waiting.erase(at);
    }
    std::size_t inside = 0;
    for (const auto& [start, waiting] : whole)
        if (start >= inside && takeRecord(run, waiting, found)) inside = start + waiting.head.size;
}

ItemSearch::Tried ItemSearch::tryAt(Run& run, std::size_t offset, std::vector<FoundItem>& found) {
    const bool boundary = boundaries_.contains(offset);
    if (offset == 0 && matchesCallsignHead(run.from(0))) return tryCallsign(run);
    const std::optional<ItemHead> head = readItemHead(run.from(offset));
    if (!head) return Tried::NoItem;
    const Waiting at{.start = offset, .head = *head};
    if (offset + head->size > run.end()) {
        if (boundary) return Tried::Incomplete;
        run.waiting.emplace(offset + head->size, at);
        return Tried::NoItem;
    }
    // Eight zero bytes are an empty item's: only a boundary tells it from a file's zeros.
    if (!boundary && head->size == head->header) return Tried::NoItem;
    return takeRecord(run, at, found) ? Tried::Taken : Tried::NoItem;
}

ItemSearch::Tried ItemSearch::tryCallsign(Run& run) {
    if (run.bytes.size() < kCallsignItemBytes) return Tried::Incomplete;
    callsign_ = decodeCallsignItem(run.from(0).first<kCallsignItemBytes>(), sender_);
    if (!callsign_) return Tried::NoItem;
    close(run, 0, {.end = kCallsignItemBytes, .content = false, .described = true});
    return Tried::Taken;
}

// A whole record, if its checksum says it is an item's. One of content that then does not open
// gives no item, and what lies inside is still not looked at: a sender could nest thousands such.
bool ItemSearch::takeRecord(Run& run, const Waiting& at, std::vector<FoundItem>& found) {
    const auto record = run.from(at.start).first(at.head.size);
    const std::optional<std::size_t> original = originalBytes(record, at.head);
    if (!original) return false;
    const std::size_t from = at.start - run.start;
    if (run.crc.of(run.bytes, from + at.head.header, from + at.head.size, work_) !=
        item::sealedCrc(record))
        return false;
    const std::size_t end = at.start + record.size();
    const bool described = boundaries_.contains(at.start);
    bool content = false;
    if (at.head.metadata()) {
        std::optional<ItemMetadata> metadata = decodeMetadata(record.subspan(at.head.header));
        if (!metadata) return false;
        metadata_[end] = std::move(*metadata);
    } else {
        std::optional<std::vector<std::uint8_t>> bytes = openRecord(record, at.head, kMaxFileBytes);
        if (at.head.compressed()) work_ += *original;
        content = bytes.has_value();
        if (bytes)
            found.push_back({.item = {.metadata = describe(at.start),
                                      .bytes = std::move(*bytes),
                                      .end = static_cast<std::uint32_t>(end)},
                             .described = described});
    }
    close(run, at.start, {.end = end, .content = content, .described = described});
    return true;
}

ItemMetadata ItemSearch::describe(std::size_t start) const {
    const auto described = metadata_.find(start);
    return described != metadata_.end() ? described->second : ItemMetadata{};
}

// Nothing inside a record read is an item of the stream, and the next one begins at its end: an
// item given from there already is described by it, any other offset is tried again as a boundary.
void ItemSearch::close(Run& run, std::size_t start, Record record) {
    records_.emplace(start, record);
    subtract(run.untried, start, record.end);
    std::erase_if(run.waiting, [&](const auto& w) {
        return w.second.start >= start && w.second.start < record.end;
    });
    boundaries_.insert(start);
    boundaries_.insert(record.end);
    const auto next = records_.find(record.end);
    if (next == records_.end()) {
        if (record.end >= run.headsEnd()) return;
        subtract(run.untried, record.end, record.end + 1);
        run.untried.emplace(record.end, record.end + 1);
    } else if (next->second.content && !std::exchange(next->second.described, true)) {
        described_.push_back({.end = static_cast<std::uint32_t>(next->second.end),
                              .metadata = describe(record.end)});
    }
}

std::size_t ItemSearch::heldBytes() const {
    std::size_t bytes = 0;
    for (const auto& [start, run] : runs_)
        bytes += run.bytes.size();
    return bytes;
}

std::size_t ItemSearch::holes() const {
    if (runs_.empty()) return 0;
    return runs_.size() - (runs_.begin()->first == 0 ? 1 : 0);
}

}  // namespace ultra::link
