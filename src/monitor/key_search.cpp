#include "monitor/key_search.hpp"

#include <algorithm>

#include "wire/data_frame.hpp"

namespace ultra::monitor {

void SeqSearch::listen(wire::StationHash from, wire::StationHash to,
                       std::span<const Names::Name> callees) {
    if (from == from_ && to == to_) return;
    from_ = from;
    to_ = to;
    entries_.clear();
    fitted_.clear();
    for (const Names::Name& callee : callees) {
        const std::uint32_t pair = wire::callPairKey(from, to, callee.key);
        for (std::uint32_t seq = 0; seq <= 0xFFFF; ++seq) {
            const auto s = static_cast<std::uint16_t>(seq);
            entries_.push_back({wire::dataKey(pair, s), callee.key, s});
        }
    }
    std::ranges::sort(entries_, {}, &Entry::data_key);
}

std::optional<FoundCall> SeqSearch::fit(std::uint32_t data_key) {
    std::optional<FoundCall> found;
    for (const Entry& e : std::ranges::equal_range(entries_, data_key, {}, &Entry::data_key)) {
        const bool again = std::ranges::any_of(fitted_, [&](const Entry& f) {
            return f.seq == e.seq && f.callee_key == e.callee_key;
        });
        if (again)
            found = FoundCall{.call = {.caller = from_, .callee = to_, .seq = e.seq},
                              .callee_key = e.callee_key};
        else
            fitted_.push_back(e);
    }
    return found;
}

void CalleeSearch::offer(const PathKey& known) {
    if (std::ranges::find(tried_, known.pair) != tried_.end()) return;
    if (tried_.size() == kMaxPaths) tried_.pop_front();
    tried_.push_back(known.pair);
    if (waiting_.size() == kMaxPaths) waiting_.erase(waiting_.begin());
    waiting_.push_back({.known = known});
}

std::vector<FoundCall> CalleeSearch::step() {
    std::vector<FoundCall> found;
    if (waiting_.empty()) return found;
    Path& path = waiting_.back();
    const PathKey& known = path.known;
    for (const std::uint32_t key :
         wire::calleeKeysOf(known.from(), known.to(), known.pair, path.next, kKeysPerStep))
        found.push_back({.call = known.call, .callee_key = key});
    path.next += kKeysPerStep;
    if (path.next >> 32 != 0) waiting_.pop_back();
    return found;
}

}  // namespace ultra::monitor
