#include "rx/sense_change.hpp"

#include <algorithm>
#include <cmath>

#include "dsp/gamma_law.hpp"
#include "rx/sense_lines.hpp"

namespace ultra::rx {
namespace {

// A bin's rise counts up to three times the noise: one strong line is the line test's, and a
// bounded term gives the sum a tail that a bound can hold.
constexpr double kMostRise = 2.0;

double rise(double ratio) {
    const double over = std::clamp(ratio - 1.0, 0.0, kMostRise);
    return over * over;
}

// The rises of a bin of noise at equal steps of probability: the block's average over the past's,
// each of its Gamma law.
std::vector<double> noiseRises(std::size_t shape, std::size_t past_shape) {
    constexpr int kSteps = 400;
    constexpr int kPastSteps = 20;
    std::vector<double> rises;
    const auto level = [](std::size_t of, double tail) {
        return dsp::gammaTailQuantile(of, tail) / static_cast<double>(of);
    };
    for (int j = 0; j < kPastSteps; ++j) {
        const double past = level(past_shape, (j + 0.5) / kPastSteps);
        for (int i = 0; i < kSteps; ++i)
            rises.push_back(rise(level(shape, (i + 0.5) / kSteps) / past));
    }
    return rises;
}

// Chernoff's bound: the mean of n independent rises passes s with probability at most
// exp(-n (t s - ln E e^(t rise))) for every t > 0.
double meanAt(std::span<const double> rises, double n, double chance) {
    double lowest = 1e9;
    constexpr int kTilts = 60;
    for (int i = 0; i < kTilts; ++i) {
        const double tilt = 0.1 * std::pow(1.12, i);
        double sum = 0.0;
        for (const double r : rises)
            sum += std::exp(tilt * r);
        const double log_mean = std::log(sum / static_cast<double>(rises.size()));
        lowest = std::min(lowest, (log_mean - std::log(chance) / n) / tilt);
    }
    return lowest;
}

}  // namespace

ChangeSense::ChangeSense(std::size_t frames, std::size_t past_frames, std::size_t bins,
                         double chance)
    // Neighbouring bins correlate by 4/9 in power.
    : limit_(meanAt(
          noiseRises(independentSpectra(frames, bins), independentSpectra(past_frames, bins)),
          static_cast<double>(bins) / (1.0 + 8.0 / 9.0), chance)),
      ratios_(bins),
      ordered_(bins) {}

float ChangeSense::medianOf(std::span<const float> values) {
    std::ranges::copy(values, ordered_.begin());
    const auto middle = ordered_.begin() + static_cast<std::ptrdiff_t>(ordered_.size() / 2);
    std::ranges::nth_element(ordered_, middle);
    return *middle;
}

double ChangeSense::strength(std::span<const float> block, std::span<const float> past) {
    // Past the filter's edges there is no noise to rise from: a crash's splatter through the AGC
    // shows there and nowhere else.
    const float outside = medianOf(past) / static_cast<float>(kPassbandSpread);
    for (std::size_t k = 0; k < ratios_.size(); ++k)
        ratios_[k] = past[k] > outside ? block[k] / past[k] : 0.0F;
    const float middle = medianOf(ratios_);
    if (!(middle > 0.0F)) return 0.0;
    double sum = 0.0;
    for (const float ratio : ratios_)
        sum += rise(ratio / middle);
    return sum / static_cast<double>(ratios_.size()) / limit_;
}

}  // namespace ultra::rx
