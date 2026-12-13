#include "dsp/cholesky.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <span>

namespace ultra::dsp {

void solveSpd(std::span<double> a, std::span<double> b) {
    const std::size_t n = b.size();
    if (n == 0 || a.size() % n != 0 || a.size() / n != n) return;  // divided: cannot wrap
    for (std::size_t j = 0; j < n; ++j) {
        double diagonal = a[j * n + j];
        for (std::size_t k = 0; k < j; ++k)
            diagonal -= a[j * n + k] * a[j * n + k];
        // The noise on the diagonal keeps it positive; only rounding can take it to 0.
        const double root = std::sqrt(std::max(diagonal, 1e-300));
        a[j * n + j] = root;
        for (std::size_t i = j + 1; i < n; ++i) {
            double sum = a[i * n + j];
            for (std::size_t k = 0; k < j; ++k)
                sum -= a[i * n + k] * a[j * n + k];
            a[i * n + j] = sum / root;
        }
    }
    for (std::size_t i = 0; i < n; ++i) {
        double sum = b[i];
        for (std::size_t k = 0; k < i; ++k)
            sum -= a[i * n + k] * b[k];
        b[i] = sum / a[i * n + i];
    }
    for (std::size_t i = n; i-- > 0;) {
        double sum = b[i];
        for (std::size_t k = i + 1; k < n; ++k)
            sum -= a[k * n + i] * b[k];
        b[i] = sum / a[i * n + i];
    }
}

}  // namespace ultra::dsp
