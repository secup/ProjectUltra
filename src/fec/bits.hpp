#pragma once

// Bit access on MSB-first byte blocks, the layout of every block fec takes and gives, and the
// known bits a decode starts from: the turbo codec's and the signatures' alike.

#include <cstddef>
#include <cstdint>
#include <span>

#include "fec/codec.hpp"

namespace ultra::fec {

inline int bitOf(std::span<const std::uint8_t> bytes, std::size_t i) {
    return (bytes[i / 8] >> (7 - i % 8)) & 1;
}

inline void setBit(std::span<std::uint8_t> bytes, std::size_t i, int bit) {
    const auto mask = static_cast<std::uint8_t>(0x80U >> (i % 8));
    bytes[i / 8] = static_cast<std::uint8_t>(bit != 0 ? bytes[i / 8] | mask : bytes[i / 8] & ~mask);
}

// info cleared, then every known bit set as given.
inline void startFromKnown(std::span<std::uint8_t> info, KnownBits known) {
    for (std::uint8_t& byte : info)
        byte = 0;
    for (std::size_t i = 0; i < known.mask.size() * 8; ++i) {
        if (bitOf(known.mask, i) != 0) setBit(info, i, bitOf(known.values, i));
    }
}

}  // namespace ultra::fec
