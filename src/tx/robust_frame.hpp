#pragma once

// A robust frame's audio: the dual chirp, then the frame's air bits on 16-FSK or DPSK, every
// sample within the transmitter's peak. 16-FSK and the chirp have a constant envelope at the peak;
// a DPSK frame (eight carriers summed) is scaled so its largest sample reaches the peak, so every
// frame leaves at the same peak whatever its modulation.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/rung.hpp"

namespace ultra::tx {

// Air bits one data symbol of a robust modulation carries: 4 (16-FSK), 8 (DBPSK), 16 (DQPSK).
std::size_t robustBitsPerSymbol(Modulation modulation);

// The air bits of a frame sized in whole symbols: the fewest symbols that hold `min_air_bits`,
// times the bits per symbol. A frame is never padded; the code is rate-matched to this length
// instead.
std::size_t robustAirBits(Modulation modulation, std::size_t min_air_bits);

// The frame's audio. `air` holds `air_bits` bits packed MSB-first, as fec::Codec::encode writes
// them; air_bits must be a whole number of symbols (robustAirBits). modulation: Fsk16, Dbpsk or
// Dqpsk. peak: the largest sample, in full scale.
std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak);

}  // namespace ultra::tx
