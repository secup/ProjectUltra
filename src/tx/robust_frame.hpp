#pragma once

// A robust frame carries the dual chirp and a spread or DQPSK payload. Both leave
// at the same peak analytic envelope.

#include <cstddef>
#include <cstdint>
#include <span>
#include <vector>

#include "base/band.hpp"
#include "base/rung.hpp"
#include "sync/chirp.hpp"
#include "tx/peak_control.hpp"

namespace ultra::tx {

// Peak control on `band`'s chirp band. Constant-envelope signals clip at their envelope RMS.
PeakControl constantEnvelopeControl(Band band);
PeakControl robustPeakControl(Band band, Modulation modulation);

// The frame's audio on `band`: its Full chirp, then the band's modem of `modulation`. `air` holds
// `air_bits` bits packed MSB-first, as fec::Codec::encode writes them; air_bits must be a whole
// number of symbols (phy::robustAirBits). modulation: one of the band's (phy::robustModems). peak:
// the largest sample, in full scale. A frame behind another chirp is robustBurst of one member.
std::vector<float> robustFrame(Band band, Modulation modulation, std::span<const std::uint8_t> air,
                               std::size_t air_bits, double peak);

// A burst's dual chirp: its band's at `length` (a Short one only where sync::hasShortChirp), in
// `order` (DownUp: link's mark).
struct RobustAnchor {
    Band band;
    sync::ChirpOrder order = sync::ChirpOrder::UpDown;
    sync::ChirpLength length = sync::ChirpLength::Full;
};

// A burst's audio: one dual chirp, `anchor`, then every member's frame back
// to back, each `air_bits` long (a whole number of symbols, DPSK's with its own reference symbol),
// so member k starts exactly k frames after the chirp. The members are peak-controlled as one
// payload: one lead-in on the chirp's closing gap and one tail, never a gap between members. One
// member is robustFrame.
std::vector<float> robustBurst(Modulation modulation,
                               std::span<const std::vector<std::uint8_t>> members,
                               std::size_t air_bits, double peak, RobustAnchor anchor);

}  // namespace ultra::tx
