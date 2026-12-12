#include "sync/clock_tracker.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <numeric>
#include <vector>

namespace ultra::sync {

namespace {

// Student's t at 1 - 0.0027 / 2 for 1..7 degrees of freedom (kWindowBursts - 1): the two-sided
// 3-sigma normal tail. Computed by integrating t's density; t at 1 degree is 235.8, at 7 4.53.
constexpr std::array<double, ClockTracker::kWindowBursts - 1> kStudentT{
    235.784, 19.206, 9.219, 6.620, 5.507, 4.904, 4.530};

// Theil-Sen: the median of the pairwise slopes, so one member misread in a fade does not tilt the
// line. Points at one nominal place give no slope.
double medianSlope(std::span<const ClockPoint> points) {
    std::vector<double> slopes;
    for (std::size_t i = 0; i < points.size(); ++i)
        for (std::size_t j = i + 1; j < points.size(); ++j) {
            const double run = points[j].nominal - points[i].nominal;
            if (run != 0.0) slopes.push_back((points[j].offset - points[i].offset) / run);
        }
    if (slopes.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::ranges::sort(slopes);
    const std::size_t n = slopes.size();
    return n % 2 == 1 ? slopes[n / 2] : 0.5 * (slopes[n / 2 - 1] + slopes[n / 2]);
}

}  // namespace

void ClockTracker::addBurst(std::span<const ClockPoint> members) {
    if (members.size() < 2) return;
    const double slope = medianSlope(members);
    if (!std::isfinite(slope) || std::abs(slope) > kMaxPlausibleSlope) return;
    slopes_.push_back(slope);
    if (slopes_.size() > kWindowBursts) slopes_.pop_front();
}

double ClockTracker::slope() const {
    if (slopes_.empty()) return 0.0;
    return std::accumulate(slopes_.begin(), slopes_.end(), 0.0) /
           static_cast<double>(slopes_.size());
}

double ClockTracker::standardError() const {
    const std::size_t n = slopes_.size();
    if (n < 2) return std::numeric_limits<double>::infinity();
    const double mean = slope();
    double squares = 0.0;
    for (const double s : slopes_)
        squares += (s - mean) * (s - mean);
    return std::sqrt(squares / static_cast<double>(n - 1) / static_cast<double>(n));
}

bool ClockTracker::significant() const {
    const std::size_t n = slopes_.size();
    if (n < 2) return false;
    return std::abs(slope()) > kStudentT[n - 2] * standardError();
}

double ClockTracker::ratio() const {
    return significant() ? 1.0 + slope() : 1.0;
}

}  // namespace ultra::sync
