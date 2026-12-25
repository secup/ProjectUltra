#pragma once

// New energy in part of the band (docs/design/rx.md, Is the frequency in use): the newest block's
// spectrum over the blocks before it. Voice spreads its power over dozens of bins that no line
// test finds one by one; the receiver's own shape and gain divide out.

#include <cstddef>
#include <span>
#include <vector>

namespace ultra::rx {

class ChangeSense {
   public:
    // `frames`: the spectra in the block; `past_frames`: in the blocks before it; `bins`: the
    // band's. Wrong on noise with probability `chance` a decision.
    ChangeSense(std::size_t frames, std::size_t past_frames, std::size_t bins, double chance);

    // The sums over the block and over the blocks before it, in the band's bins. How far the
    // band's rises pass what noise reaches with `chance`: above 1 is a signal's start.
    double strength(std::span<const float> block, std::span<const float> past);

   private:
    // The median of `values`, by a partial sort of the scratch copy.
    float medianOf(std::span<const float> values);

    double limit_;
    std::vector<float> ratios_;
    std::vector<float> ordered_;
};

}  // namespace ultra::rx
