#include "rx/sense_voice.hpp"

#include <algorithm>
#include <cassert>
#include <numeric>

#include "rx/sense_lines.hpp"
#include "rx/sense_rise.hpp"

namespace ultra::rx {
namespace {

// What one spectrum's group counts for at most, times that spectrum's median: a spectrum of a
// crash's few milliseconds is far rougher than noise. Of noise's groups two in a hundred thousand
// pass it (Gamma, 3.9 independent bins' worth).
constexpr float kMostOver = 5.0F;

// The variance over its squared mean of noise's power in `bins` neighbouring bins, averaged over
// `frames`: next bins correlate by 4/9, the ones after by 1/36, spectra half a length apart by
// 1/36.
double cellSpread(double bins, double frames) {
    const double across = (1.0 + 2.0 * ((bins - 1.0) * 4.0 / 9.0 + (bins - 2.0) / 36.0) / bins);
    return across / bins * (1.0 + 2.0 * (frames - 1.0) / frames / 36.0) / frames;
}

// The sum of a group's rises, block by block, over its own mean.
double risesOf(std::span<const double> cells, std::size_t group, std::size_t groups) {
    double sum = 0.0;
    for (std::size_t at = group; at < cells.size(); at += groups)
        sum += cells[at];
    if (!(sum > 0.0)) return 0.0;
    const double mean = sum * static_cast<double>(groups) / static_cast<double>(cells.size());
    double rises = 0.0;
    for (std::size_t at = group; at < cells.size(); at += groups)
        rises += rise(cells[at] / mean);
    return rises;
}

float middleOf(std::span<float> values) {
    const auto middle = values.begin() + static_cast<std::ptrdiff_t>(values.size() / 2);
    std::ranges::nth_element(values, middle);
    return *middle;
}

}  // namespace

VoiceSense::VoiceSense(Band band, std::size_t frames, std::size_t blocks, double chance)
    : wide_(band == Band::Wide),
      first_bin_(wide_ ? 0 : sentBins(band).first - kSide * kGroupBins),
      groups_(wide_ ? kMostGroups : 3 * kSide),
      asked_(wide_ ? kMostGroups : 2 * kSide),
      frames_(frames),
      limits_(blocks + 1),
      levels_(blocks * frames) {
    // The median a cell is held against is made of the same cells: its noise takes from their
    // spread what it adds.
    const double spread = cellSpread(kGroupBins, static_cast<double>(frames));
    for (std::size_t held = kLeastBlocks; held <= blocks; ++held) {
        const auto n = static_cast<double>(held);
        // The mean a cell is held against holds the cell itself.
        const auto shape = static_cast<std::size_t>(1.0 / (spread * (1.0 - 1.0 / n)));
        limits_[held] =
            riseLimit({.shape = shape, .past_shape = 0}, n * static_cast<double>(asked_), chance);
    }
}

void VoiceSense::add(std::span<const float, kSenseBins> power) {
    Groups& level = levels_[next_];
    level.fill(0.0F);
    for (std::size_t k = 0; k < groups_ * kGroupBins; ++k)
        level[k / kGroupBins] += power[first_bin_ + k];
    const float sum = std::accumulate(level.begin(), level.end(), 0.0F);
    if (!(sum > 0.0F)) return;
    for (float& x : level)
        x /= sum;
    next_ = (next_ + 1) % levels_.size();
    held_ = std::min(held_ + 1, levels_.size());
}

void VoiceSense::close() {
    if (held_ < kLeastBlocks * frames_)
        strength_ = 0.0;
    else if (wide_)
        strength_ = unrest(0);
    else
        strength_ = std::min(unrest(0), unrest(kSide));
}

double VoiceSense::unrest(std::size_t first) const {
    Groups shape{};
    for (const Groups& level : std::span(levels_).first(held_))
        for (std::size_t g = 0; g < asked_; ++g)
            shape[g] += level[first + g];
    // Past the filter's edges nothing says whether a signal is there.
    Groups scratch = shape;
    const float least =
        middleOf(std::span(scratch).first(asked_)) / static_cast<float>(kPassbandSpread);
    std::array<std::size_t, kMostGroups> passed{};
    std::size_t count = 0;
    for (std::size_t g = 0; g < asked_; ++g)
        if (shape[g] > least) passed[count++] = g;
    if (!wide_ && count < asked_) return 0.0;

    // Each spectrum over its own median, so that a crash or a gain step divides out.
    const std::size_t blocks = held_ / frames_;
    std::vector<double> cells(blocks * count);
    for (std::size_t frame = 0; frame < blocks * frames_; ++frame) {
        const Groups& level = levels_[frame];
        for (std::size_t i = 0; i < count; ++i)
            scratch[i] = level[first + passed[i]] / shape[passed[i]];
        Groups ordered = scratch;
        const float middle = middleOf(std::span(ordered).first(count));
        if (!(middle > 0.0F)) continue;
        for (std::size_t i = 0; i < count; ++i)
            cells[frame / frames_ * count + i] += std::min(scratch[i] / middle, kMostOver);
    }
    double total = 0.0;
    double strongest = 0.0;
    for (std::size_t i = 0; i < count; ++i) {
        const double rises = risesOf(cells, i, count);
        total += rises;
        strongest = std::max(strongest, rises);
    }
    const std::size_t counted = wide_ ? asked_ : asked_ - 1;
    if (!wide_) total -= strongest;
    return total / static_cast<double>(blocks * counted) / limits_[blocks];
}

}  // namespace ultra::rx
