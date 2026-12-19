#include "link/tail.hpp"

#include <algorithm>
#include <cassert>
#include <cstdint>
#include <limits>
#include <vector>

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
    assert(due >= 1 && due <= slots && due < 32);
    const double p = std::clamp(loss.p, 0.0, 1.0);
    const double q = std::clamp(loss.q, 0.0, 1.0);
    // The chain's other transition, P(lost | kept), from its stationary loss p.
    const double r = p < 1.0 ? std::clamp(p * (1.0 - q) / (1.0 - p), 0.0, 1.0) : 1.0;
    // Without copies the only success path keeps every slot. Follow its transitions in the
    // same order as the mask pass below, without allocating the other states.
    if (due == slots) {
        double all_kept = 1.0 - p;
        for (std::size_t j = 1; j < slots; ++j)
            all_kept *= 1.0 - r;
        return 1.0 - all_kept;
    }
    const std::size_t masks = std::size_t{1} << due;
    // prob[state][kept]: the last slot lost (state 1) or kept (0), `kept` the pieces with a copy
    // decoded so far.
    std::vector<double> lost_now(masks, 0.0);
    std::vector<double> kept_now(masks, 0.0);
    lost_now[0] = p;
    kept_now[1] = 1.0 - p;  // slot 0 carries piece 0
    for (std::size_t j = 1; j < slots; ++j) {
        const std::size_t piece = std::size_t{1} << (j % due);
        std::vector<double> lost_next(masks, 0.0);
        std::vector<double> kept_next(masks, 0.0);
        for (std::size_t m = 0; m < masks; ++m) {
            const double from_lost = lost_now[m];
            const double from_kept = kept_now[m];
            lost_next[m] += from_lost * q + from_kept * r;
            kept_next[m | piece] += from_lost * (1.0 - q) + from_kept * (1.0 - r);
        }
        lost_now.swap(lost_next);
        kept_now.swap(kept_next);
    }
    return 1.0 - (lost_now[masks - 1] + kept_now[masks - 1]);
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
