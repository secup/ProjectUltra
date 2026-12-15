#include <cmath>

#include "check.hpp"
#include "dsp/gamma_law.hpp"
#include "dsp/peak.hpp"

namespace ultra::dsp {

// Gamma(1) is the unit exponential, Gamma(2) its sum of two: closed forms.
ULTRA_TEST(gammaTailMeetsItsClosedForms) {
    for (const double t : {0.0, 0.5, 3.0, 20.0}) {
        CHECK_NEAR(gammaTail(1, t), std::exp(-t), 1e-15);
        CHECK_NEAR(gammaTail(2, t), (1.0 + t) * std::exp(-t), 1e-15);
    }
}

// The quantile inverts the tail, for a small and a large shape, past the first bracket's end.
ULTRA_TEST(gammaTailQuantileInvertsTheTail) {
    CHECK_NEAR(gammaTailQuantile(1, 0.01), -std::log(0.01), 1e-12);
    for (const std::size_t shape : {std::size_t{12}, std::size_t{80}}) {
        for (const double tail : {0.05, 3e-5}) {
            const double t = gammaTailQuantile(shape, tail);
            CHECK(t > static_cast<double>(shape));
            CHECK_NEAR(gammaTail(shape, t) / tail, 1.0, 1e-9);
        }
    }
}

// A parabola's own samples give its vertex; a flat or convex triple gives none, and a vertex past
// a neighbour is held at half a spacing.
ULTRA_TEST(parabolicPeakFindsTheVertex) {
    const auto parabola = [](double x) { return 5.0 - 2.0 * (x - 0.3) * (x - 0.3); };
    CHECK_NEAR(parabolicPeak(parabola(-1.0), parabola(0.0), parabola(1.0)), 0.3, 1e-12);
    CHECK(parabolicPeak(1.0, 1.0, 1.0) == 0.0);
    CHECK(parabolicPeak(2.0, 1.0, 2.0) == 0.0);
    CHECK(parabolicPeak(0.0, 1.0, 1.5) == 0.5);  // the vertex past the right sample: clamped
}

}  // namespace ultra::dsp
