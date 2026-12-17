#pragma once

// Bit access on MSB-first byte blocks: bit i is byte i / 8's bit 7 - i % 8, so bit 0 is the first
// byte's top bit. The layout of every block fec takes and gives, phy maps to the air and wire
// packs.

#include <cstddef>
#include <cstdint>
#include <span>

namespace ultra {

constexpr int bitOf(std::span<const std::uint8_t> bytes, std::size_t i) {
    return (bytes[i / 8] >> (7 - i % 8)) & 1;
}

constexpr void setBit(std::span<std::uint8_t> bytes, std::size_t i, int bit) {
    const auto mask = static_cast<std::uint8_t>(0x80U >> (i % 8));
    bytes[i / 8] = static_cast<std::uint8_t>(bit != 0 ? bytes[i / 8] | mask : bytes[i / 8] & ~mask);
}

}  // namespace ultra
