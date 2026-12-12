// SplitMix64's outputs, pinned at compile time against the reference algorithm.

#include <cstdint>

#include "base/splitmix64.hpp"

namespace ultra {

namespace {

constexpr std::uint64_t nthOutput(std::uint64_t seed, int n) {
    std::uint64_t value = 0;
    for (int i = 0; i < n; ++i)
        value = splitmix64Next(seed);
    return value;
}

}  // namespace

// Seed 0's first output is the reference implementation's published value.
static_assert(nthOutput(0, 1) == 0xE220A8397B1DCDAFULL);
static_assert(nthOutput(0, 2) == 0x6E789E6AA1B965F4ULL);
static_assert(nthOutput(42, 1) == 0xBDD732262FEB6E95ULL);
static_assert(nthOutput(42, 2) == 0x28EFE333B266F103ULL);

}  // namespace ultra
