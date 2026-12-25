#include "rx/sense_rise.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <vector>

#include "dsp/gamma_law.hpp"

namespace ultra::rx {

double rise(double ratio) {
    constexpr double kMostRise = 2.0;
    const double over = std::clamp(ratio - 1.0, 0.0, kMostRise);
    return over * over;
}

double riseLimit(NoiseRatio ratio, double count, double chance) {
    // The rises of noise at equal steps of probability.
    constexpr int kSteps = 400;
    constexpr int kPastSteps = 20;
    std::vector<double> rises;
    const auto level = [](std::size_t shape, double tail) {
        return dsp::gammaTailQuantile(shape, tail) / static_cast<double>(shape);
    };
    for (int j = 0; j < kPastSteps; ++j) {
        const double past =
            ratio.past_shape == 0 ? 1.0 : level(ratio.past_shape, (j + 0.5) / kPastSteps);
        for (int i = 0; i < kSteps; ++i)
            rises.push_back(rise(level(ratio.shape, (i + 0.5) / kSteps) / past));
        if (ratio.past_shape == 0) break;
    }
    // Chernoff: the mean of n rises with log moment generating function K passes m with probability
    // at most e^(n (K(t) - t m)), for every t; so the limit is the least of (K(t) + ln(1/p) / n) /
    // t.
    const double bits = -std::log(chance) / count;
    double least = std::numeric_limits<double>::infinity();
    constexpr int kTilts = 80;
    for (int i = 0; i < kTilts; ++i) {
        const double t = 0.05 * std::pow(1.1, i);
        double sum = 0.0;
        for (const double r : rises)
            sum += std::exp(t * r);
        least = std::min(least, (std::log(sum / static_cast<double>(rises.size())) + bits) / t);
    }
    return least;
}

}  // namespace ultra::rx
