#include "sweep_common/statistics.hpp"

#include <algorithm>
#include <array>
#include <charconv>
#include <cmath>
#include <cstddef>
#include <iterator>
#include <limits>
#include <vector>

namespace ultra::sweep {

std::pair<double, double> wilson(std::uint64_t k, std::uint64_t n) {
    constexpr double kZ = 1.959964;  // the standard normal's two-sided 95 % point
    const auto nn = static_cast<double>(n);
    const double p = static_cast<double>(k) / nn;
    const double centre = (p + kZ * kZ / (2.0 * nn)) / (1.0 + kZ * kZ / nn);
    const double half =
        kZ * std::sqrt(p * (1.0 - p) / nn + kZ * kZ / (4.0 * nn * nn)) / (1.0 + kZ * kZ / nn);
    return {std::max(0.0, centre - half), std::min(1.0, centre + half)};
}

std::string exact(double value) {
    std::array<char, 32> text{};
    const auto result = std::to_chars(text.data(), text.data() + text.size(), value);
    return {text.data(), result.ptr};
}

namespace {

// A point's FER held half a frame inside 0 and 1, as a log-odds.
double heldLogit(const FerPoint& point) {
    const auto frames = static_cast<double>(point.frames);
    const double held =
        std::clamp(static_cast<double>(point.failures) / frames, 0.5 / frames, 1.0 - 0.5 / frames);
    return std::log(held / (1.0 - held));
}

}  // namespace

double crossingDb(std::span<const FerPoint> curve, double fer) {
    if (curve.empty()) return std::numeric_limits<double>::quiet_NaN();
    std::vector<FerPoint> sorted(curve.begin(), curve.end());
    std::ranges::sort(sorted, {}, &FerPoint::snr_db);
    const double target = std::log(fer / (1.0 - fer));
    // The first point at or under the target: the curve falls through between it and the one
    // before, or at it when it is exactly there.
    const auto under = std::ranges::find_if(
        sorted, [target](const FerPoint& point) { return heldLogit(point) <= target; });
    if (under == sorted.end()) return std::numeric_limits<double>::infinity();
    const double high = heldLogit(*under);
    if (high == target) return under->snr_db;
    if (under == sorted.begin()) return -std::numeric_limits<double>::infinity();
    const FerPoint& before = *std::prev(under);
    const double low = heldLogit(before);
    const double t = (target - low) / (high - low);
    return before.snr_db + t * (under->snr_db - before.snr_db);
}

}  // namespace ultra::sweep
