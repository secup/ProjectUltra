// Connection - file-local helpers shared by the connection*.cpp translation units.
// Private to src/protocol; moved verbatim from connection.cpp (stateless, made inline).
#pragma once

#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {

inline constexpr size_t kMaxQueuedPayloads = 32;

// The wideband OFDM control profile's constellation: every one-codeword control frame (descriptor,
// ACK, MODE_CHANGE, TURN_REQUEST, DISCONNECT) is QPSK R1/4 on the air whatever the data modulation
// (streaming_control_profile::profileForDataMode; OFDM is coherent-only).
inline constexpr Modulation kWideOFDMControlModulation = Modulation::QPSK;

inline bool seqBefore(uint16_t a, uint16_t b) {
    return a != b && static_cast<uint16_t>(b - a) < 0x8000;
}

} // namespace protocol
} // namespace ultra
