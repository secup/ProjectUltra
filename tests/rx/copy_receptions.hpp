#pragma once

// Synthetic receptions for the copy combiner's tests: random codewords read on a BPSK/AWGN
// channel with consistent LLRs, held through a CopyCombiner.

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/splitmix64.hpp"
#include "phy/soft_bits.hpp"
#include "rx/copy_combiner.hpp"
#include "sim/random.hpp"

namespace ultra::rx::test {

inline constexpr std::size_t kBits = 1296;

inline std::vector<std::uint8_t> randomBits(std::uint64_t seed) {
    std::vector<std::uint8_t> bits(kBits);
    for (std::uint8_t& bit : bits)
        bit = static_cast<std::uint8_t>(splitmix64Next(seed) >> 63U);
    return bits;
}

// One reception of `bits` on a BPSK/AWGN channel at mean |LLR| `strength`: LLR = 2y/s2 with
// y = +-1 + noise, so its mean is strength and its variance 2 strength (a consistent LLR).
inline std::vector<float> reception(const std::vector<std::uint8_t>& bits, double strength,
                                    sim::Random& random) {
    std::vector<float> llrs(bits.size());
    for (std::size_t i = 0; i < bits.size(); ++i) {
        const double sign = bits[i] == 0 ? 1.0 : -1.0;
        llrs[i] =
            static_cast<float>(sign * strength + std::sqrt(2.0 * strength) * random.gaussian());
    }
    return llrs;
}

inline phy::SoftSymbols symbolsOf(std::span<const float> llrs) {
    static constexpr std::array<std::size_t, 2> kLabels{0, 1};
    phy::SoftSymbols symbols;
    symbols.reset(kLabels, 1, llrs.size());
    for (std::size_t i = 0; i < llrs.size(); ++i)
        symbols.metric[2 * i] = llrs[i];  // hypothesis 0 against 1: the LLR itself
    return symbols;
}

// A reception held and confirmed (its frame refused as every shape); its id.
inline std::size_t keep(CopyCombiner& combiner, std::size_t shape, std::size_t epoch,
                        const std::vector<float>& llrs) {
    const std::array<std::size_t, 1> id{combiner.hold(shape, epoch, symbolsOf(llrs), llrs)};
    combiner.confirm(id);
    return id[0];
}

}  // namespace ultra::rx::test
