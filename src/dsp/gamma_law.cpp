#include "dsp/gamma_law.hpp"

#include <cassert>
#include <cmath>

namespace ultra::dsp {

double gammaTail(std::size_t shape, double t) {
    double term = std::exp(-t);
    double sum = term;
    for (std::size_t i = 1; i < shape; ++i) {
        term *= t / static_cast<double>(i);
        sum += term;
    }
    return sum;
}

// The tail falls from 1 at 0 to 0: the bracket doubles from the mean until the tail is under the
// target, then 64 halvings take it below a double's resolution (52 bits).
double gammaTailQuantile(std::size_t shape, double tail) {
    assert(shape >= 1 && tail > 0.0 && tail < 1.0);
    double low = 0.0;
    double high = static_cast<double>(shape);
    while (gammaTail(shape, high) > tail) {
        low = high;
        high *= 2.0;
    }
    for (int i = 0; i < 64; ++i) {
        const double middle = 0.5 * (low + high);
        (gammaTail(shape, middle) > tail ? low : high) = middle;
    }
    return high;
}

}  // namespace ultra::dsp
