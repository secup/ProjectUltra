#pragma once

// Test inputs drawn the same on every platform: standard library distributions differ between
// implementations, so a seed would name different samples on each.

#include <cstdint>

#include "base/splitmix64.hpp"

namespace ultra::dsp::test {

// Uniform in [-1, 1), from 53 random bits of the next SplitMix64 output.
inline float uniformSample(std::uint64_t& state) {
    const double unit = static_cast<double>(splitmix64Next(state) >> 11) * 0x1.0p-53;
    return static_cast<float>(2.0 * unit - 1.0);
}

}  // namespace ultra::dsp::test
