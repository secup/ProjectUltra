#pragma once

// The rises of a voice's power over its surroundings (docs/design/rx.md, Is the frequency in use),
// and what noise makes of their mean.

#include <cstddef>

namespace ultra::rx {

// What a power `ratio` times its reference counts for: the square of its rise, up to three times
// the reference. One strong line is the line test's, and a bounded term gives the sum a tail that
// a law can hold.
double rise(double ratio);

// The independent spectra a power is the average of, and its reference; 0 for a reference whose
// own noise is counted in `shape`.
struct NoiseRatio {
    std::size_t shape;
    std::size_t past_shape;
};

// What the mean of `count` independent rises passes on noise with probability `chance` at most.
double riseLimit(NoiseRatio ratio, double count, double chance);

}  // namespace ultra::rx
