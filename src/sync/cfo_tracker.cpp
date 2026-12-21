#include "sync/cfo_tracker.hpp"

#include <cmath>
#include <limits>

namespace ultra::sync {

void CfoTracker::chirp(double cfo_hz, double phantom_bound_hz, SampleTime at) {
    if (!std::isfinite(cfo_hz) || !(phantom_bound_hz >= 0.0)) return;
    held_ = CfoPrior{.hz = cfo_hz, .bound_hz = phantom_bound_hz, .certified = false};
    since_ = at;
}

namespace {

bool usable(const CfoReading& r) {
    return std::isfinite(r.read_hz) && std::isfinite(r.measured_hz) && r.sigma_hz > 0.0 &&
           std::isfinite(r.sigma_hz);
}

}  // namespace

std::optional<CfoPrior> certifiedBy(std::span<const CfoReading> reads) {
    double weight = 0.0;
    double sum = 0.0;
    for (const CfoReading& r : reads) {
        if (!usable(r)) continue;
        const double w = 1.0 / (r.sigma_hz * r.sigma_hz);
        weight += w;
        sum += w * r.measured_hz;
    }
    if (!(weight > 0.0)) return std::nullopt;
    const double measured = sum / weight;
    double grid = 0.0;
    double gap = std::numeric_limits<double>::infinity();
    for (const CfoReading& r : reads)
        if (usable(r) && std::abs(r.read_hz - measured) < gap) {
            grid = r.read_hz;
            gap = std::abs(r.read_hz - measured);
        }
    return CfoPrior{.hz = grid, .bound_hz = gap + 3.0 / std::sqrt(weight), .certified = true};
}

void CfoTracker::accepted(std::span<const CfoReading> reads, SampleTime at) {
    const std::optional<CfoPrior> certified = certifiedBy(reads);
    if (!certified) return;
    held_ = certified;
    since_ = at;
}

std::optional<CfoPrior> CfoTracker::prior(SampleTime at) const {
    if (!held_) return std::nullopt;
    CfoPrior now = *held_;
    if (at > since_) now.bound_hz += kDialDriftHzPerS * secondsFromSamples(at - since_);
    return now;
}

}  // namespace ultra::sync
