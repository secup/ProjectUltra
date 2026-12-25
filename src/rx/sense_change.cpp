#include "rx/sense_change.hpp"

#include <algorithm>

#include "rx/sense_lines.hpp"
#include "rx/sense_rise.hpp"

namespace ultra::rx {
ChangeSense::ChangeSense(std::size_t frames, std::size_t past_frames, std::size_t bins,
                         double chance)
    // Neighbouring bins correlate by 4/9 in power.
    : limit_(riseLimit({.shape = independentSpectra(frames, bins),
                        .past_shape = independentSpectra(past_frames, bins)},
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
