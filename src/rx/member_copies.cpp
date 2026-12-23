#include "rx/member_copies.hpp"

#include <algorithm>
#include <functional>
#include <utility>

#include "base/arq_limits.hpp"
#include "rx/copy_combiner.hpp"

namespace ultra::rx {

namespace {

// Whether a frame of one cut can be a frame of the other: an epoch not heard may be any.
bool sameCut(const FrameCut& a, const FrameCut& b) {
    return a.rung == b.rung && (!a.epoch || !b.epoch || *a.epoch == *b.epoch);
}

// Whether a proven burst of cut `now` ended a held copy's frames: another cut, or one of no epoch
// heard, which a burst that names its own cannot vouch for.
bool ended(const FrameCut& held, const FrameCut& now) {
    return !sameCut(held, now) || (now.epoch && !held.epoch);
}

bool isFrame(const HeldMember& held, const SoftSigns& codeword, double related) {
    return held.llrs.size() == codeword.bits().size() &&
           provenSameCodeword(codeword, held.signs, related);
}

// Whether two readings placed their member on the same air. Two readings of one burst place it a
// few samples apart, two members of one burst a whole member.
bool sameAir(StreamSpan a, StreamSpan b) {
    const SampleTime shared = std::min(a.end, b.end) - std::max(a.start, b.start);
    return 2 * shared > std::min(a.end - a.start, b.end - b.start);
}

}  // namespace

std::optional<JoinedMember> BurstCopies::join(std::span<const float> llrs) const {
    if (call_->held_.empty() && failed_.empty()) return std::nullopt;
    std::optional<JoinedMember> joined;
    const SoftSigns signs(llrs);
    std::vector<StreamSpan> used{air_};
    const auto add = [&](const HeldMember& held) {
        if (held.llrs.size() != llrs.size() || !sameMember(signs, held.signs)) return;
        if (std::ranges::any_of(used, [&](StreamSpan air) { return sameAir(air, held.air); }))
            return;
        used.push_back(held.air);
        if (!joined) joined = JoinedMember{.llrs = {llrs.begin(), llrs.end()}};
        std::ranges::transform(joined->llrs, held.llrs, joined->llrs.begin(), std::plus<>{});
        ++joined->copies;
    };
    if (cleared_ == call_->cleared_)
        for (const MemberCopies::Held& held : call_->held_)
            if (sameCut(held.cut, cut_) && !MemberCopies::withdrawn(held)) add(held.member);
    for (const HeldMember& held : failed_)
        add(held);
    return joined;
}

void BurstCopies::failed(std::vector<float> llrs) {
    HeldMember member(std::move(llrs), air_);
    const bool done = std::ranges::any_of(decoded_, [&member](const Codeword& codeword) {
        return isFrame(member, codeword.signs, codeword.related);
    });
    if (!done) failed_.push_back(std::move(member));
}

void BurstCopies::decoded(std::span<const float> codeword, double related) {
    const Codeword frame{.signs = SoftSigns(codeword), .related = related};
    for (const MemberCopies::Held& held : call_->held_)
        if (isFrame(held.member, frame.signs, related)) done_.push_back(held.id);
    std::erase_if(failed_, [&frame](const HeldMember& held) {
        return isFrame(held, frame.signs, frame.related);
    });
    decoded_.push_back(frame);
}

BurstCopies::BurstCopies(const MemberCopies& call, FrameCut cut)
    : call_(&call), cut_(cut), cleared_(call.cleared_) {}

bool MemberCopies::withdrawn(const Held& held) {
    return held.provisional && held.provisional->expired();
}

std::size_t MemberCopies::size() const {
    return held_.size() - static_cast<std::size_t>(std::ranges::count_if(held_, withdrawn));
}

void MemberCopies::hold(BurstCopies& burst, const std::optional<Provisional>& provisional) {
    for (HeldMember& member : burst.failed_)
        held_.push_back({.id = next_id_++,
                         .cut = burst.cut_,
                         .member = std::move(member),
                         .bursts_then = bursts_,
                         .decoded_then = decoded_,
                         .provisional = provisional});
    burst.failed_.clear();
}

void MemberCopies::offer(BurstCopies& burst) {
    std::erase_if(held_, withdrawn);
    if (burst.cleared_ == cleared_) hold(burst, burst.reading_);
}

void MemberCopies::clear() {
    held_.clear();
    ++cleared_;
}

void MemberCopies::close(bool proven, BurstCopies burst) {
    if (burst.cleared_ != cleared_) return;  // of frames re-cut since: it says nothing of the held
    std::erase_if(held_, [&](const Held& held) {
        return withdrawn(held) || (proven && ended(held.cut, burst.cut_)) ||
               std::ranges::find(burst.done_, held.id) != burst.done_.end();
    });
    for (Held& held : held_)
        if (held.provisional && held.provisional->lock() == burst.reading_)
            held.provisional.reset();
    hold(burst, std::nullopt);
    bursts_ += proven ? 1 : 0;
    decoded_ += burst.decoded_.size();
    std::erase_if(held_, [this](const Held& held) {
        return bursts_ - held.bursts_then >= static_cast<std::size_t>(kMaxSends) ||
               decoded_ - held.decoded_then >= CopyCombiner::kHoldDecodes;
    });
    // A reading not yet proven never pushes a confirmed copy out.
    while (std::cmp_greater(std::ranges::count_if(held_, confirmed), kCapacity))
        held_.erase(std::ranges::find_if(held_, confirmed));
}

}  // namespace ultra::rx
