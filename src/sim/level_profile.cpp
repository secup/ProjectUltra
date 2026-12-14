#include "sim/level_profile.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <utility>

namespace ultra::sim {

LevelProfile::LevelProfile(std::vector<LevelPoint> points) : points_(std::move(points)) {
    for (std::size_t i = 0; i < points_.size(); ++i) {
        assert(std::isfinite(points_[i].t_s) && std::isfinite(points_[i].db));
        assert(i == 0 || points_[i].t_s > points_[i - 1].t_s);
    }
}

double LevelProfile::dbAt(double t_s) const {
    if (points_.empty()) return 0.0;
    if (t_s <= points_.front().t_s) return points_.front().db;
    if (t_s >= points_.back().t_s) return points_.back().db;
    const auto after = std::ranges::upper_bound(points_, t_s, {}, &LevelPoint::t_s);
    const LevelPoint& b = *after;
    const LevelPoint& a = *(after - 1);
    return a.db + (b.db - a.db) * (t_s - a.t_s) / (b.t_s - a.t_s);
}

LevelProfile slowFade(Random random, double sigma_db, double tau_s, double duration_s,
                      double step_s) {
    assert(sigma_db >= 0.0 && tau_s > 0.0 && duration_s >= 0.0 && step_s > 0.0);
    // The exact discretisation of an Ornstein-Uhlenbeck process: x' = a x + sqrt(1 - a^2) sigma w,
    // stationary from the first sample (drawn from the process's own distribution).
    const double a = std::exp(-step_s / tau_s);
    const double innovation = sigma_db * std::sqrt(1.0 - a * a);
    const auto steps = static_cast<std::size_t>(std::ceil(duration_s / step_s));
    std::vector<LevelPoint> points;
    points.reserve(steps + 1);
    double level = sigma_db * random.gaussian();
    for (std::size_t k = 0; k <= steps; ++k) {
        points.push_back({.t_s = static_cast<double>(k) * step_s, .db = level});
        level = a * level + innovation * random.gaussian();
    }
    return LevelProfile(std::move(points));
}

}  // namespace ultra::sim
