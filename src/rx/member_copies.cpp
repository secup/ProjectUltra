#include "rx/member_copies.hpp"

#include <algorithm>
#include <functional>
#include <utility>

#include "rx/copy_combiner.hpp"

namespace ultra::rx {

bool MemberCopies::isCopy(const Held& held, RungCode rung, std::span<const float> llrs) {
    return held.rung == rung && held.llrs.size() == llrs.size() &&
           sameCodeword(llrs, held.llrs, CopyCombiner::kUnrelated);
}

std::optional<std::vector<float>> MemberCopies::join(RungCode rung,
                                                     std::span<const float> llrs) const {
    std::optional<std::vector<float>> joined;
    for (const Held& held : held_) {
        if (!isCopy(held, rung, llrs)) continue;
        if (!joined) joined.emplace(llrs.begin(), llrs.end());
        std::ranges::transform(*joined, held.llrs, joined->begin(), std::plus<>{});
    }
    return joined;
}

void MemberCopies::hold(RungCode rung, std::vector<float> llrs) {
    if (held_.size() == kCapacity) held_.pop_front();
    held_.push_back({.rung = rung, .llrs = std::move(llrs)});
}

void MemberCopies::release(RungCode rung, std::span<const float> llrs) {
    std::erase_if(held_, [&](const Held& held) { return isCopy(held, rung, llrs); });
}

}  // namespace ultra::rx
