#include <cmath>
#include <cstddef>
#include <vector>

#include "check.hpp"
#include "dsp/cholesky.hpp"

namespace ultra::dsp {

// A known 3 x 3 system: a = L L^T with L = [[2, 0, 0], [1, 3, 0], [-1, 2, 4]], x = (1, -2, 0.5),
// b = a x. The solve gives x back to rounding, and leaves the factor L in a's lower triangle.
ULTRA_TEST(aKnownSpdSystemIsSolved) {
    std::vector<double> a = {4, 2, -2, 2, 10, 5, -2, 5, 21};
    const std::vector<double> x = {1.0, -2.0, 0.5};
    std::vector<double> b(3, 0.0);
    for (std::size_t i = 0; i < 3; ++i)
        for (std::size_t j = 0; j < 3; ++j)
            b[i] += a[i * 3 + j] * x[j];
    solveSpd(a, b);
    for (std::size_t i = 0; i < 3; ++i)
        CHECK_NEAR(b[i], x[i], 1e-12);
    CHECK_NEAR(a[0], 2.0, 1e-12);
    CHECK_NEAR(a[3], 1.0, 1e-12);
    CHECK_NEAR(a[4], 3.0, 1e-12);
    CHECK_NEAR(a[6], -1.0, 1e-12);
    CHECK_NEAR(a[7], 2.0, 1e-12);
    CHECK_NEAR(a[8], 4.0, 1e-12);
}

// A singular matrix (rank 1) gives finite values, never NaN; an empty system is nothing to do, and
// a matrix of the wrong size leaves both spans as they were.
ULTRA_TEST(aSingularSystemStaysFinite) {
    std::vector<double> a = {1, 1, 1, 1};
    std::vector<double> b = {1.0, 1.0};
    solveSpd(a, b);
    CHECK(std::isfinite(b[0]) && std::isfinite(b[1]));
    std::vector<double> none;
    solveSpd(none, none);
    std::vector<double> short_a = {4, 2, 2};
    std::vector<double> c = {1.0, 2.0};
    solveSpd(short_a, c);
    CHECK(c[0] == 1.0 && c[1] == 2.0 && short_a[0] == 4.0);
}

}  // namespace ultra::dsp
