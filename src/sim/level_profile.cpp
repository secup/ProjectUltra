#include "sim/level_profile.hpp"

#include <cassert>
#include <cmath>
#include <utility>

#include "sim/piecewise.hpp"

namespace ultra::sim {

LevelProfile::LevelProfile(std::vector<LevelPoint> points) : points_(std::move(points)) {
    assert((piecewiseValid<LevelPoint, &LevelPoint::db>(points_)));
}

double LevelProfile::dbAt(double t_s) const {
    return piecewiseAt<LevelPoint, &LevelPoint::db>(points_, t_s);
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
