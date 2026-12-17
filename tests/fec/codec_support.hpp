#pragma once

// Test support for the codec: hex vectors, a check that accepts one known block, and BPSK over
// AWGN with a portable Gaussian (fec's tests may not use sim's generator).

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <numbers>
#include <span>
#include <string_view>
#include <vector>

#include "base/bits.hpp"
#include "base/splitmix64.hpp"
#include "fec/codec.hpp"

namespace ultra::fec::test {

inline std::vector<std::uint8_t> fromHex(std::string_view hex) {
    std::vector<std::uint8_t> bytes(hex.size() / 2);
    for (std::size_t i = 0; i < bytes.size(); ++i) {
        const auto nibble = [&hex](std::size_t at) {
            const char c = hex[at];
            return c <= '9' ? c - '0' : c - 'a' + 10;
        };
        bytes[i] = static_cast<std::uint8_t>(nibble(2 * i) * 16 + nibble(2 * i + 1));
    }
    return bytes;
}

// An InfoCheck that accepts exactly the block `context` points to (a std::vector<std::uint8_t>).
inline bool acceptsExpected(std::span<const std::uint8_t> info, const void* context) {
    const auto& expected = *static_cast<const std::vector<std::uint8_t>*>(context);
    return std::equal(info.begin(), info.end(), expected.begin(), expected.end());
}

inline InfoCheck checkFor(const std::vector<std::uint8_t>& expected) {
    return {acceptsExpected, &expected};
}

class Gaussian {
   public:
    explicit Gaussian(std::uint64_t seed) : state_(seed) {}
    double next() {  // Box-Muller on two 53-bit uniforms
        const double u1 = (static_cast<double>(splitmix64Next(state_) >> 11) + 1.0) * 0x1.0p-53;
        const double u2 = static_cast<double>(splitmix64Next(state_) >> 11) * 0x1.0p-53;
        return std::sqrt(-2.0 * std::log(u1)) * std::cos(2.0 * std::numbers::pi * u2);
    }
    std::uint8_t byte() { return static_cast<std::uint8_t>(splitmix64Next(state_)); }

   private:
    std::uint64_t state_;
};

// The LLRs of `air` (packed MSB-first) sent as BPSK over AWGN at `ebn0_db` per information bit.
inline std::vector<Llr> bpskAwgn(std::span<const std::uint8_t> air, const CodeSpec& spec,
                                 double ebn0_db, Gaussian& noise) {
    const double rate = static_cast<double>(spec.info_bits) / static_cast<double>(spec.air_bits);
    const double sigma = std::sqrt(1.0 / (2.0 * rate * std::pow(10.0, ebn0_db / 10.0)));
    std::vector<Llr> llrs(spec.air_bits);
    for (std::size_t a = 0; a < spec.air_bits; ++a) {
        const int bit = bitOf(air, a);
        const double y = (bit != 0 ? -1.0 : 1.0) + sigma * noise.next();
        llrs[a] = static_cast<Llr>(2.0 * y / (sigma * sigma));
    }
    return llrs;
}

}  // namespace ultra::fec::test
