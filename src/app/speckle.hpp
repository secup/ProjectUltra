#pragma once

// Calms a waterfall without blurring what is in it. Noise, and a burst that sounds like it, is
// grainy only because each level averages few transforms. Where the levels around one differ by no
// more than that, it gives way to their average; where they differ by more there is a carrier, a
// chirp or an edge, and it stays (docs/design/app.md, The waterfall).

#include <array>
#include <cstddef>
#include <span>

#include "app/spectrum_grid.hpp"

namespace ultra::app {

class SpeckleFilter {
   public:
    // How far around it a level looks: 0.15 s and 59 Hz either way.
    static constexpr std::size_t kLines = 3;
    static constexpr std::size_t kBins = 10;

    // Successive lines, the one to calm in the middle, and null where there is none.
    using Around = std::array<const SpectrumPowers*, 2 * kLines + 1>;

    // `window`: what each transform saw its audio through.
    explicit SpeckleFilter(std::span<const float> window);

    SpectrumPowers calmed(const Around& lines) const;

   private:
    // Variance over squared mean, of noise's power: in a line, and in kLines' average.
    double line_;
    double lines_;
};

}  // namespace ultra::app
