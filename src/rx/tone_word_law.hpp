#pragma once

// What a tone word's energy reaches on noise alone. Read at a start, a word of `known` symbols,
// each on its own tone, and `unknown` symbols, each on the strongest of `tones` (its bits not yet
// decoded), holds over the noise per bin the sum of `known` Exp(1) bins and of `unknown` maxima of
// `tones` Exp(1) bins: a bin's energy over its mean is Exp(1) on white noise, and distinct DFT bins
// of white noise are independent (docs/design/rx.md, Tone ACK).

#include <cstddef>

namespace ultra::rx {

struct ToneWordLaw {
    std::size_t known = 0;    // symbols read on their own tone
    std::size_t unknown = 0;  // symbols read on their strongest tone
    std::size_t tones = 1;    // the tones an unknown symbol may be
};

// The level the word's energy over the noise per bin exceeds on noise alone with probability
// `chance`, 0 < chance < 1/2.
double noiseLevel(const ToneWordLaw& law, double chance);

}  // namespace ultra::rx
