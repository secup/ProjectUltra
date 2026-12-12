#pragma once

// SplitMix64 (G. Steele, D. Lea and C. Flood, "Fast splittable pseudorandom number generators",
// OOPSLA 2014): the integer-only generator behind every pseudo-random table, seed and stream of the
// modem. Integer arithmetic only, so every platform draws the same values from the same state.

#include <cstdint>

namespace ultra {

// Advances `state` and returns its next output.
constexpr std::uint64_t splitmix64Next(std::uint64_t& state) {
    state += 0x9E3779B97F4A7C15ULL;
    std::uint64_t z = state;
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

}  // namespace ultra
