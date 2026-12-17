#include <cmath>
#include <complex>
#include <cstddef>
#include <limits>
#include <optional>

#include "check.hpp"
#include "phy/symbol_grid.hpp"

namespace ultra::phy {

namespace {

// Terms of weight w at angle + and - spread, alternating: the resultant's angle is `angle`, and the
// delta method's standard error is tan(spread) / sqrt(n) (the terms' spread across the mean
// direction, n w^2 sin^2(spread), over |sum| = n w cos(spread)).
RotationFit spreadFit(double angle, double spread, std::size_t n) {
    RotationFit fit;
    for (std::size_t k = 0; k < n; ++k)
        fit.add(0.7 * std::polar(1.0, angle + (k % 2 == 0 ? spread : -spread)));
    return fit;
}

}  // namespace

ULTRA_TEST(aRotationFitReadsItsAngleAndTheDeltaMethodsError) {
    const std::optional<RotationFit::Reading> reading = spreadFit(0.1, 0.2, 16).read();
    CHECK(reading.has_value());
    if (!reading) return;
    CHECK(std::abs(reading->angle - 0.1) < 1e-12);
    CHECK(std::abs(reading->sigma - std::tan(0.2) / 4.0) < 1e-12);
    // 0.1 rad is 1.97 standard errors: a reading, not a significant one.
    CHECK(!reading->significant);
    const std::optional<RotationFit::Reading> far = spreadFit(0.3, 0.2, 16).read();
    CHECK(far.has_value() && far->significant);  // 5.9 standard errors
}

ULTRA_TEST(aMeasuredZeroIsNoResidualEvenAtNoError) {
    // Every term at angle 0: the angle and its error are both 0. Significance is strictly beyond
    // kResidualSignificance errors, so a coherent 0 is no evidence of a residual (DPSK's `>=` read
    // it as one before the readings were one).
    const std::optional<RotationFit::Reading> reading = spreadFit(0.0, 0.0, 8).read();
    CHECK(reading.has_value());
    if (!reading) return;
    CHECK(reading->angle == 0.0 && reading->sigma == 0.0 && !reading->significant);
    // A coherent nonzero rotation is significant at an error of 0 (its roundoff, under the square
    // root, ~1e-9 rad).
    const std::optional<RotationFit::Reading> turned = spreadFit(0.05, 0.0, 8).read();
    CHECK(turned.has_value() && turned->sigma < 1e-6 && turned->significant);
}

ULTRA_TEST(aCancellingOrEmptyFitHasNoAngle) {
    CHECK(!RotationFit{}.read().has_value());
    RotationFit cancelling;
    cancelling.add({1.0, 0.0});
    cancelling.add({-1.0, 0.0});
    CHECK(!cancelling.read().has_value());
}

ULTRA_TEST(aWeakPhasorIsNeverSignificant) {
    // Two terms nearly opposed: a resultant far under the Rayleigh bound, whatever its angle reads.
    RotationFit weak;
    weak.add(std::polar(1.0, 1.0));
    weak.add(std::polar(1.0, 1.0 + 3.0));
    const std::optional<RotationFit::Reading> reading = weak.read();
    CHECK(reading.has_value() && !reading->significant);
}

ULTRA_TEST(carrierSnrDbIsOneConvention) {
    constexpr double kInf = std::numeric_limits<double>::infinity();
    CHECK(std::abs(carrierSnrDb(1.0, 0.1) - 10.0) < 1e-12);
    CHECK(carrierSnrDb(0.0, 1.0) == -kInf);   // no signal: no reading
    CHECK(carrierSnrDb(-1.0, 1.0) == -kInf);  // a signal estimate below 0: no reading
    CHECK(carrierSnrDb(0.0, 0.0) == -kInf);   // silence: never 0/0
    CHECK(carrierSnrDb(1.0, 0.0) == kInf);    // a heard signal over digital silence
}

}  // namespace ultra::phy
