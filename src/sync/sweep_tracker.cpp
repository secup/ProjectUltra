#include "sync/sweep_tracker.hpp"

#include <algorithm>
#include <cmath>

namespace ultra::sync {

double pathLevel(double strongest) {
    const double noise_amplitude = std::sqrt(-std::log(kFalsePathProbability));
    const double sidelobe_and_noise =
        std::pow(std::sqrt(kSidelobeLevel * strongest) + noise_amplitude, 2.0);
    return std::min(strongest, std::max(kPathLevel * strongest, sidelobe_and_noise));
}

SweepTracker::SweepTracker(double threshold, SampleTime max_spread)
    : threshold_(threshold), max_spread_(max_spread) {}

std::optional<SweepPeak> SweepTracker::step(SampleTime position, double strength) {
    std::optional<SweepPeak> closed;
    if (open_ && (position - last_above_ > max_spread_ || position - opened_ > 2 * max_spread_)) {
        closed = close();
        open_ = false;
    }
    if (open_ && previous_ >= threshold_ && previous_ > previous2_ && previous_ >= strength) {
        // The parabola through the maximum and its neighbours.
        const double curvature = previous2_ - 2.0 * previous_ + strength;
        const double fraction = curvature < 0.0 ? 0.5 * (previous2_ - strength) / curvature : 0.0;
        paths_.push_back({.position = position - 1,
                          .fraction = std::clamp(fraction, -0.5, 0.5),
                          .strength = previous_});
    }
    if (strength >= threshold_) {
        if (!open_) {
            open_ = true;
            opened_ = position;
            paths_.clear();
        }
        last_above_ = position;
    }
    previous2_ = previous_;
    previous_ = strength;
    return closed;
}

SweepPeak SweepTracker::close() const {
    double strongest = 0.0;
    for (const SweepPeak& path : paths_)
        strongest = std::max(strongest, path.strength);
    // The cluster opened above the threshold, so it holds a maximum unless it closed on its
    // span while still rising; then its last value stands for it.
    if (paths_.empty()) return {.position = last_above_, .fraction = 0.0, .strength = previous_};
    // The strongest path itself qualifies, so the search always finds one.
    const double level = pathLevel(strongest);
    const SweepPeak earliest = *std::ranges::find_if(
        paths_, [level](const SweepPeak& path) { return path.strength >= level; });
    return {.position = earliest.position, .fraction = earliest.fraction, .strength = strongest};
}

}  // namespace ultra::sync
