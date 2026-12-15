#include "phy/information_curve.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

#include "base/units.hpp"
#include "phy/constellation.hpp"

namespace ultra::phy {

namespace {

// The information table: per coded bit, every kTableStepDb from kTableLowDb to kTableHighDb,
// interpolated monotonically between its points (Fritsch-Carlson). Below it the information is
// proportional to the SNR (its slope at 0); above it, the table's last value.
constexpr double kTableLowDb = -20.0;
constexpr double kTableHighDb = 45.0;
constexpr double kTableStepDb = 1.0;

}  // namespace

InformationCurve::InformationCurve(Modulation modulation) {
    const Constellation constellation = constellationOf(modulation);
    const auto bits = static_cast<double>(constellation.bits);
    const auto points =
        static_cast<std::size_t>(std::lround((kTableHighDb - kTableLowDb) / kTableStepDb)) + 1;
    values_.resize(points);
    for (std::size_t i = 0; i < points; ++i)
        values_[i] =
            bicmInformation(constellation,
                            powerRatioFromDb(kTableLowDb + static_cast<double>(i) * kTableStepDb)) /
            bits;
    slopes_.assign(points, 0.0);
    std::vector<double> secant(points - 1);
    for (std::size_t i = 0; i + 1 < points; ++i)
        secant[i] = (values_[i + 1] - values_[i]) / kTableStepDb;
    slopes_.front() = secant.front();
    slopes_.back() = secant.back();
    for (std::size_t i = 1; i + 1 < points; ++i)
        slopes_[i] =
            secant[i - 1] * secant[i] <= 0.0 ? 0.0 : 2.0 / (1.0 / secant[i - 1] + 1.0 / secant[i]);

    // The quadrature eventually rounds to full information. Do not
    // search through repeated knots or a numerical reversal at the top.
    while (last_ + 1 < points && values_[last_] < 1.0 && values_[last_] < values_[last_ + 1])
        ++last_;
}

double InformationCurve::at(double snr) const {
    if (std::isnan(snr)) return snr;
    const double low = powerRatioFromDb(kTableLowDb);
    if (snr <= low) return values_.front() * std::max(snr, 0.0) / low;
    const double db = dbFromPowerRatio(snr);
    if (db >= kTableHighDb) return values_.back();
    const double position = (db - kTableLowDb) / kTableStepDb;
    const auto i = std::min(static_cast<std::size_t>(position), values_.size() - 2);
    return interpolate(i, position - static_cast<double>(i));
}

double InformationCurve::interpolate(std::size_t i, double t) const {
    const double t2 = t * t;
    const double t3 = t2 * t;
    return (2.0 * t3 - 3.0 * t2 + 1.0) * values_[i] +
           (t3 - 2.0 * t2 + t) * kTableStepDb * slopes_[i] +
           (-2.0 * t3 + 3.0 * t2) * values_[i + 1] + (t3 - t2) * kTableStepDb * slopes_[i + 1];
}

EquivalentSnr InformationCurve::inverse(double information) const {
    if (!std::isfinite(information))
        return {std::numeric_limits<double>::quiet_NaN(), CurveLimit::Invalid};
    if (information <= values_.front()) return {kTableLowDb, CurveLimit::Low};
    if (information >= std::min(1.0, values_[last_]))
        return {kTableLowDb + static_cast<double>(last_) * kTableStepDb, CurveLimit::High};

    const auto end = values_.begin() + static_cast<std::ptrdiff_t>(last_ + 1);
    const auto upper = std::lower_bound(values_.begin(), end, information);
    const auto i = static_cast<std::size_t>(upper - values_.begin()) - 1;
    // Bisect one cubic in its local coordinate, without taking a log
    // on each iteration. A mantissa's worth of halvings bounds the work
    // even at a knot with zero slope.
    double low = 0.0;
    double high = 1.0;
    for (int step = 0; step < std::numeric_limits<double>::digits; ++step) {
        const double mid = (low + high) * 0.5;
        const double value = interpolate(i, mid);
        if (value == information)
            return {kTableLowDb + (static_cast<double>(i) + mid) * kTableStepDb, CurveLimit::None};
        (value < information ? low : high) = mid;
    }
    return {kTableLowDb + (static_cast<double>(i) + high) * kTableStepDb, CurveLimit::None};
}

}  // namespace ultra::phy
