#pragma once

// What a level or a dial profile shares: a value over air time, piecewise linear between its
// points, held before the first and after the last (level_profile.hpp, dial_profile.hpp).

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>

namespace ultra::sim {

// The points' times are finite and strictly increasing, their values finite.
template <typename Point, double Point::* Value>
bool piecewiseValid(std::span<const Point> points) {
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (!std::isfinite(points[i].t_s) || !std::isfinite(points[i].*Value)) return false;
        if (i > 0 && !(points[i].t_s > points[i - 1].t_s)) return false;
    }
    return true;
}

// The value at `t_s`: 0 with no points.
template <typename Point, double Point::* Value>
double piecewiseAt(std::span<const Point> points, double t_s) {
    if (points.empty()) return 0.0;
    if (t_s <= points.front().t_s) return points.front().*Value;
    if (t_s >= points.back().t_s) return points.back().*Value;
    const auto after = std::ranges::upper_bound(points, t_s, {}, &Point::t_s);
    const Point& b = *after;
    const Point& a = *(after - 1);
    return a.*Value + (b.*Value - a.*Value) * (t_s - a.t_s) / (b.t_s - a.t_s);
}

}  // namespace ultra::sim
