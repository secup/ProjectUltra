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
    if (open_ && spent(position)) {
        closed = close();
        open_ = false;
    }
    if (open_ && previous_ >= threshold_ && previous_ > previous2_ && previous_ >= strength)
        addPath(position - 1, strength);
    if (strength >= threshold_) {
        if (!open_) {
            open_ = true;
            opened_ = position;
            paths_.clear();
            strongest_ = 0.0;
        }
        last_above_ = position;
    }
    previous2_ = previous_;
    previous_ = strength;
    return closed;
}

// The local maximum at `position` (the previous value, `next` the one after it): the parabola
// through it and its neighbours places it. A new strongest path may raise the path level past
// earlier ones, so the earliest path is found again.
void SweepTracker::addPath(SampleTime position, double next) {
    const double curvature = previous2_ - 2.0 * previous_ + next;
    const double fraction = curvature < 0.0 ? 0.5 * (previous2_ - next) / curvature : 0.0;
    paths_.push_back(
        {.position = position, .fraction = std::clamp(fraction, -0.5, 0.5), .strength = previous_});
    if (previous_ <= strongest_) return;
    strongest_ = previous_;
    // The strongest path itself qualifies, so the search always finds one.
    const double level = pathLevel(strongest_);
    const auto qualifies = [level](const SweepPeak& path) { return path.strength >= level; };
    earliest_ = static_cast<std::size_t>(std::ranges::find_if(paths_, qualifies) - paths_.begin());
}

// An open arrival ends once the statistic has stayed below the threshold one spread, once it
// spans two from its earliest path, or three from its first sample: a skirt more than a spread
// ahead of the earliest path is no path's (Doppler smears a path by kappa f_D, about 100 samples
// at 500 Hz on ITU Poor, under the spread's 240), and the bound keeps every cluster finite.
bool SweepTracker::spent(SampleTime position) const {
    return position - last_above_ > max_spread_ || position - spanStart() > 2 * max_spread_ ||
           position - opened_ > 3 * max_spread_;
}

// An arrival spans from its earliest path: lags above the threshold before it (the skirt of a path
// that Doppler smeared, a sidelobe) are not paths and do not shorten it.
SampleTime SweepTracker::spanStart() const {
    return paths_.empty() ? opened_ : paths_[earliest_].position;
}

SweepPeak SweepTracker::close() const {
    // The cluster opened above the threshold, so it holds a maximum unless it closed on its
    // span while still rising; then its last value stands for it.
    if (paths_.empty()) return {.position = last_above_, .fraction = 0.0, .strength = previous_};
    const SweepPeak& earliest = paths_[earliest_];
    return {.position = earliest.position, .fraction = earliest.fraction, .strength = strongest_};
}

}  // namespace ultra::sync
