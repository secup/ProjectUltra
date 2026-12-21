#include "rx/member_copies.hpp"

#include <algorithm>
#include <functional>
#include <utility>

#include "base/arq_limits.hpp"
#include "rx/copy_combiner.hpp"

namespace ultra::rx {

std::optional<JoinedMember> BurstCopies::join(RungCode rung, std::span<const float> llrs) const {
    std::optional<JoinedMember> joined;
    const auto add = [&](std::span<const float> held) {
        if (held.size() != llrs.size() || !sameCodeword(llrs, held, CopyCombiner::kUnrelated))
            return;
        if (!joined) joined = JoinedMember{.llrs = {llrs.begin(), llrs.end()}};
        std::ranges::transform(joined->llrs, held, joined->llrs.begin(), std::plus<>{});
        ++joined->copies;
    };
    for (const MemberCopies::Held& held : call_->held_)
        if (held.rung == rung) add(held.llrs);
    for (const std::vector<float>& held : failed_)
        add(held);
    return joined;
}

void MemberCopies::close(RungCode rung, bool proven, BurstCopies burst) {
    if (proven) std::erase_if(held_, [rung](const Held& held) { return held.rung != rung; });
    for (std::vector<float>& llrs : burst.failed_)
        held_.push_back({.rung = rung,
                         .llrs = std::move(llrs),
                         .bursts_then = bursts_,
                         .decoded_then = decoded_});
    bursts_ += proven ? 1 : 0;
    decoded_ += burst.decoded_.size();
    std::erase_if(held_, [&](const Held& held) {
        if (bursts_ - held.bursts_then >= static_cast<std::size_t>(kMaxSends)) return true;
        if (decoded_ - held.decoded_then >= CopyCombiner::kHoldDecodes) return true;
        return std::ranges::any_of(burst.decoded_, [&](const BurstCopies::Codeword& codeword) {
            return held.llrs.size() == codeword.llrs.size() &&
                   provenSameCodeword(codeword.llrs, held.llrs, codeword.related);
        });
    });
    while (held_.size() > kCapacity)
        held_.pop_front();
}

}  // namespace ultra::rx
