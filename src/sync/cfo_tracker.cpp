#include "sync/cfo_tracker.hpp"

#include <cmath>

namespace ultra::sync {

void CfoTracker::chirp(double cfo_hz, double phantom_bound_hz, SampleTime at) {
    if (!std::isfinite(cfo_hz) || !(phantom_bound_hz >= 0.0)) return;
    held_ = CfoPrior{.hz = cfo_hz, .bound_hz = phantom_bound_hz, .certified = false};
    since_ = at;
}

void CfoTracker::accepted(std::span<const CfoReading> reads, SampleTime at) {
    double weight = 0.0;
    double sum = 0.0;
    for (const CfoReading& r : reads) {
        if (!std::isfinite(r.read_hz) || !(r.sigma_hz > 0.0) || !std::isfinite(r.sigma_hz))
            continue;
        const double w = 1.0 / (r.sigma_hz * r.sigma_hz);
        weight += w;
        sum += w * r.read_hz;
    }
    if (!(weight > 0.0)) return;
    held_ = CfoPrior{.hz = sum / weight, .bound_hz = 3.0 / std::sqrt(weight), .certified = true};
    since_ = at;
}

std::optional<CfoPrior> CfoTracker::prior(SampleTime at) const {
    if (!held_) return std::nullopt;
    CfoPrior now = *held_;
    if (at > since_) now.bound_hz += kDialDriftHzPerS * secondsFromSamples(at - since_);
    return now;
}

}  // namespace ultra::sync
