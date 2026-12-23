#pragma once

// The tone ACK's air shape: a sync of 12 16-FSK tones on a Costas array, then its coded bits on
// 16-FSK, at the transmitter's peak throughout (docs/design/phy.md, Tone ACK).

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/band.hpp"

namespace ultra::phy {

inline constexpr std::size_t kAckSyncSymbols = 12;
// The coded bits: 60 symbols. With wire's 56-bit block, turbo rate 7/30.
inline constexpr std::size_t kAckAirBits = 240;

// The sync's tones, one per symbol: Welch's Costas array for the prime 17 and its primitive root
// 3 (tone k = 3^(k+1) mod 17, less one), cut to its first 12 columns, which is still a Costas
// array. At a shift of d symbols (and of any whole number of tones) the shifted sync meets its
// own tones on at most one symbol.
std::array<int, kAckSyncSymbols> ackSyncTones();

// Samples an ACK of `air_bits` coded bits puts on the air (the sync, then air_bits / 4 symbols).
std::size_t ackSamples(std::size_t air_bits, Band band = Band::Wide);

// Appends the ACK: the sync, then the coded bits (one bit per element) as fsk16Modulate sends them.
void ackModulate(std::span<const std::uint8_t> bits, double amplitude, std::vector<float>& audio,
                 Band band = Band::Wide);

}  // namespace ultra::phy
