#include "sync/clock_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace ultra::sync {

namespace {

// Student's t at 1 - 0.0027 / 2 for 1..7 degrees of freedom (kWindowBursts - 1): the two-sided
// 3-sigma normal tail. Computed by integrating t's density; t at 1 degree is 235.8, at 7 4.53.
constexpr std::array<double, ClockTracker::kWindowBursts - 1> kStudentT{
    235.784, 19.206, 9.219, 6.620, 5.507, 4.904, 4.530};

}  // namespace

// The burst's least-squares line and its residual.
void ClockTracker::addBurst(std::span<const ClockPoint> members) {
    if (members.size() < 2) return;
    double mean_x = 0.0;
    double mean_y = 0.0;
    for (const ClockPoint& p : members) {
        mean_x += p.nominal;
        mean_y += p.offset;
    }
    const auto m = static_cast<double>(members.size());
    mean_x /= m;
    mean_y /= m;
    double sxx = 0.0;
    double sxy = 0.0;
    for (const ClockPoint& p : members) {
        sxx += (p.nominal - mean_x) * (p.nominal - mean_x);
        sxy += (p.nominal - mean_x) * (p.offset - mean_y);
    }
    if (sxx <= 0.0) return;
    const double slope = sxy / sxx;
    if (!std::isfinite(slope) || std::abs(slope) > kMaxPlausibleSlope) return;
    double rss = 0.0;
    for (const ClockPoint& p : members) {
        const double off = p.offset - mean_y - slope * (p.nominal - mean_x);
        rss += off * off;
    }
    lines_.push_back({.slope = slope, .sxx = sxx, .rss = rss, .dof = members.size() - 2});
    if (lines_.size() > kWindowBursts) lines_.pop_front();
}

double ClockTracker::slope() const {
    if (lines_.empty()) return 0.0;
    double sum = 0.0;
    for (const Line& line : lines_)
        sum += line.slope;
    return sum / static_cast<double>(lines_.size());
}

std::size_t ClockTracker::residualDof() const {
    std::size_t dof = 0;
    for (const Line& line : lines_)
        dof += line.dof;
    return dof;
}

double ClockTracker::standardError() const {
    const std::size_t n = lines_.size();
    const std::size_t dof = residualDof();
    if (n < 2 || dof < kMinResidualDof) return std::numeric_limits<double>::infinity();
    const double mean = slope();
    double spread = 0.0;
    double rss = 0.0;
    double inverse_sxx = 0.0;
    for (const Line& line : lines_) {
        spread += (line.slope - mean) * (line.slope - mean);
        rss += line.rss;
        inverse_sxx += 1.0 / line.sxx;
    }
    const double count = static_cast<double>(n);
    const double between = spread / (count - 1.0);
    const double noise =
        std::max(rss / static_cast<double>(dof), kTimingFloorSamples * kTimingFloorSamples);
    const double within = noise * inverse_sxx / count;
    return std::sqrt(std::max(between, within) / count);
}

double ClockTracker::interval() const {
    const double error = standardError();
    if (!std::isfinite(error)) return error;
    const std::size_t dof = std::min(lines_.size() - 1, residualDof());
    return kStudentT[std::min(dof, kStudentT.size()) - 1] * error;
}

bool ClockTracker::significant() const {
    return std::abs(slope()) > interval();
}

double ClockTracker::ratio() const {
    return significant() ? 1.0 + slope() : 1.0;
}

double ClockTracker::ratioSpan() const {
    return std::min(kMaxPlausibleSlope, std::abs(ratio() - 1.0 - slope()) + interval());
}

}  // namespace ultra::sync
