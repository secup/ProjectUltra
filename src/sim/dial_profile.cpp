#include "sim/dial_profile.hpp"

#include <algorithm>
#include <cassert>
#include <utility>

#include "sim/piecewise.hpp"

namespace ultra::sim {

DialProfile::DialProfile(std::vector<DialPoint> points) : points_(std::move(points)) {
    assert((piecewiseValid<DialPoint, &DialPoint::hz>(points_)));
}

double DialProfile::hzAt(double t_s) const {
    return piecewiseAt<DialPoint, &DialPoint::hz>(points_, t_s);
}

DialProfile heardChange(const DialProfile& sender, const DialProfile& receiver) {
    if (sender.constant() && receiver.constant()) return {};
    std::vector<double> times;
    for (const DialProfile* profile : {&sender, &receiver})
        for (const DialPoint& point : profile->points())
            times.push_back(point.t_s);
    std::ranges::sort(times);
    const auto repeated = std::ranges::unique(times);
    times.erase(repeated.begin(), repeated.end());
    std::vector<DialPoint> points;
    points.reserve(times.size());
    for (const double t_s : times)
        points.push_back({.t_s = t_s, .hz = sender.hzAt(t_s) - receiver.hzAt(t_s)});
    return DialProfile(std::move(points));
}

DialProfile dialStep(double t_s, double hz) {
    constexpr double kRelockS = 0.001;
    return DialProfile({{.t_s = t_s, .hz = 0.0}, {.t_s = t_s + kRelockS, .hz = hz}});
}

}  // namespace ultra::sim
