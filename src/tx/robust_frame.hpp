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
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"

namespace ultra::tx {

// Peak control for a robust modulation (Fsk16, Dbpsk, Dqpsk) on the chirp's band: every robust
// signal of that modulation, the tone ACK's included, is controlled by this one rule.
PeakControl robustPeakControl(Modulation modulation);

// The frame's audio. `air` holds `air_bits` bits packed MSB-first, as fec::Codec::encode writes
// them; air_bits must be a whole number of symbols (phy::robustAirBits). modulation: Fsk16, Dbpsk
// or Dqpsk. peak: the largest sample, in full scale.
std::vector<float> robustFrame(Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak);

// A burst's audio: one dual chirp in `order` (DownUp: link's mark), then every member's frame back
// to back, each `air_bits` long (a whole number of symbols, DPSK's with its own reference symbol),
// so member k starts exactly k frames after the chirp. The members are peak-controlled as one
// payload: one lead-in on the chirp's closing gap and one tail, never a gap between members. One
// member is robustFrame.
std::vector<float> robustBurst(Modulation modulation,
                               std::span<const std::vector<std::uint8_t>> members,
                               std::size_t air_bits, double peak,
                               sync::ChirpOrder order = sync::ChirpOrder::UpDown);

}  // namespace ultra::tx
