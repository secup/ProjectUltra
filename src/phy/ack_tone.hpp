#pragma once

// The tone ACK's air shape: a sync of 12 16-FSK tones on a Costas array, then its coded bits on
// 16-FSK, at the transmitter's peak throughout (docs/design/phy.md, Tone ACK).

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/ack_shape.hpp"

namespace ultra::phy {

inline constexpr std::size_t kAckSyncSymbols = 12;
// Each shape's coded bits (base::AckShape's order), on wire's 56-bit block: Full, 60 symbols
// (turbo rate 7/30, 1.54 s with the sync), the ACK every rung may use; Short, 30 symbols (7/15,
// 0.896 s), for rungs whose own decoded bursts prove more SNR than its waterfall needs (link
// chooses; phy.md, Tone ACK).
inline constexpr std::array<std::size_t, 2> kAckAirBits{240, 120};

constexpr std::size_t ackAirBits(AckShape shape) {
    return kAckAirBits[static_cast<std::size_t>(shape)];
}

// The sync's tones, one per symbol: Welch's Costas array for the prime 17 and its primitive root
// 3 (tone k = 3^(k+1) mod 17, less one), cut to its first 12 columns, which is still a Costas
// array. At a shift of d symbols (and of any whole number of tones) the shifted sync meets its
// own tones on at most one symbol.
std::array<int, kAckSyncSymbols> ackSyncTones();

// Samples an ACK of `air_bits` coded bits puts on the air (the sync, then air_bits / 4 symbols).
std::size_t ackSamples(std::size_t air_bits);

// Appends the ACK: the sync, then the coded bits (one bit per element) as fsk16Modulate sends them.
void ackModulate(std::span<const std::uint8_t> bits, double amplitude, std::vector<float>& audio);

}  // namespace ultra::phy
