#include "link/tail.hpp"

#include <algorithm>
#include <array>
#include <cassert>
#include <limits>
#include <vector>

#include "link/arq.hpp"

namespace ultra::link {

void MemberLoss::count(const std::vector<bool>& known, const std::vector<bool>& lost) {
    assert(known.size() == lost.size());
    for (std::size_t j = 0; j < known.size(); ++j) {
        if (!known[j]) continue;
        ++members_;
        if (lost[j]) ++lost_;
        if (j == 0 || !known[j - 1] || !lost[j - 1]) continue;
        ++after_lost_;
        if (lost[j]) ++lost_after_lost_;
    }
}

LossChain MemberLoss::chain(std::size_t window) const {
    const auto prior = static_cast<double>(window);
    const double p = (static_cast<double>(lost_) + kOperatingLoss * prior) /
                     (static_cast<double>(members_) + prior);
    const double q = (static_cast<double>(lost_after_lost_) + kOperatingLoss * prior) /
                     (static_cast<double>(after_lost_) + prior);
    return {.p = p, .q = q};
}

double tailLoss(std::size_t due, std::size_t slots, LossChain loss) {
    assert(due >= 1 && due <= slots && slots <= kMaxWindow);
    const double p = std::clamp(loss.p, 0.0, 1.0);
    const double q = std::clamp(loss.q, 0.0, 1.0);
    // The chain's other transition, P(lost | kept), from its stationary loss p.
    const double r = p < 1.0 ? std::clamp(p * (1.0 - q) / (1.0 - p), 0.0, 1.0) : 1.0;
    // Without copies the only success path keeps every slot.
    if (due == slots) {
        double all_kept = 1.0 - p;
        for (std::size_t j = 1; j < slots; ++j)
            all_kept *= 1.0 - r;
        return 1.0 - all_kept;
    }
    // Only the first min(due, slots - due) pieces have a second chance. Each costs at
    // least two slots, so even the largest window needs at most half as many mask bits.
    const std::size_t repeated = std::min(due, slots - due);
    const std::size_t masks = std::size_t{1} << repeated;
    struct Paths {
        double lost;
        double kept;
    };
    // Each mask names the repeated pieces received so far. Split its probability by
    // the last slot's outcome to carry the fade across the whole burst.
    std::array<Paths, std::size_t{1} << (kMaxWindow / 2)> paths{};
    paths[0].lost = p;
    paths[1].kept = 1.0 - p;  // piece zero has a copy
    for (std::size_t j = 1; j < slots; ++j) {
        const std::size_t piece = j % due;
        // Success only sets bits. Visit the destination first so each slot advances once.
        for (std::size_t remaining = masks; remaining > 0; --remaining) {
            const std::size_t m = remaining - 1;
            const Paths from = paths[m];
            const double kept = from.lost * (1.0 - q) + from.kept * (1.0 - r);
            if (piece >= repeated) {
                // Losing the only copy rules out completion regardless of the later slots.
                paths[m] = {.lost = 0.0, .kept = kept};
                continue;
            }
            paths[m] = {.lost = from.lost * q + from.kept * r, .kept = 0.0};
            paths[m | (std::size_t{1} << piece)].kept += kept;
        }
    }
    return 1.0 - (paths[masks - 1].lost + paths[masks - 1].kept);
}

std::size_t tailSlots(TailBounds bounds, LossChain loss,
                      const std::function<SampleTime(std::size_t)>& burst, SampleTime round) {
    assert(bounds.due >= 1 && bounds.due <= bounds.window);
    const std::size_t first = std::max(bounds.due, std::min(bounds.floor, bounds.window));
    std::size_t best = bounds.window;
    double best_cost = std::numeric_limits<double>::infinity();
    for (std::size_t n = first; n <= bounds.window; ++n) {
        const double cost = static_cast<double>(burst(n)) +
                            tailLoss(bounds.due, n, loss) * static_cast<double>(round);
        if (cost < best_cost) {  // strict: a tie keeps the fewer slots
            best = n;
            best_cost = cost;
        }
    }
    return best;
}

}  // namespace ultra::link
