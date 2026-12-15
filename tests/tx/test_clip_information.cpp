#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <type_traits>

#include "base/units.hpp"
#include "check.hpp"
#include "phy/constellation.hpp"
#include "phy/information_curve.hpp"
#include "tx/clip_need.hpp"

namespace ultra::tx {

namespace {

static_assert(std::is_same_v<InformationCurve, phy::InformationCurve>);

// The clip search's reference calculation on its 1 dB grid. Evaluate
// slopes locally from adjacent secants so this check has no dependency
// on the curve's stored values, derivatives or choice of interval.
using Grid = std::array<double, 66>;  // -20 through +45 dB inclusive

double derivative(const Grid& y, std::size_t i) {
    if (i == 0) return y[1] - y[0];
    if (i == y.size() - 1) return y[i] - y[i - 1];
    const double a = y[i] - y[i - 1];
    const double b = y[i + 1] - y[i];
    return a * b <= 0.0 ? 0.0 : 2.0 / (1.0 / a + 1.0 / b);
}

double clipInformation(const Grid& y, double snr) {
    const double low = powerRatioFromDb(-20.0);
    if (snr <= low) return y.front() * std::max(snr, 0.0) / low;
    const double db = dbFromPowerRatio(snr);
    if (db >= 45.0) return y.back();
    const double position = db + 20.0;
    const auto i = std::min(static_cast<std::size_t>(position), y.size() - 2);
    const double t = position - static_cast<double>(i);
    const double t2 = t * t;
    const double t3 = t2 * t;
    return (2.0 * t3 - 3.0 * t2 + 1.0) * y[i] + (t3 - 2.0 * t2 + t) * derivative(y, i) +
           (-2.0 * t3 + 3.0 * t2) * y[i + 1] + (t3 - t2) * derivative(y, i + 1);
}

}  // namespace

ULTRA_TEST(theSharedCurvePreservesClipInformationBitForBit) {
    for (const auto modulation : {Modulation::Qpsk, Modulation::Psk8, Modulation::Qam16,
                                  Modulation::Qam32, Modulation::Qam64}) {
        const auto points = phy::constellationOf(modulation);
        const InformationCurve curve(modulation);
        Grid y{};
        for (std::size_t i = 0; i < y.size(); ++i)
            y[i] = phy::bicmInformation(points, powerRatioFromDb(static_cast<double>(i) - 20.0)) /
                   static_cast<double>(points.bits);
        // Include both extrapolations, every knot and both sides of each cubic.
        for (int step = -32 * 128; step <= 48 * 128; ++step) {
            const double snr = powerRatioFromDb(static_cast<double>(step) / 128.0);
            CHECK(std::bit_cast<std::uint64_t>(curve.at(snr)) ==
                  std::bit_cast<std::uint64_t>(clipInformation(y, snr)));
        }
    }
}

}  // namespace ultra::tx
