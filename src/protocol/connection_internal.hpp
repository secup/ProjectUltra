// Connection - file-local helpers shared by the connection*.cpp translation units.
// Private to src/protocol; moved verbatim from connection.cpp (stateless, made inline).
#pragma once

#include "connection.hpp"

#include <cstddef>
#include <cstdint>

namespace ultra {
namespace protocol {

inline constexpr size_t kMaxQueuedPayloads = 32;

inline Modulation wideOFDMControlModulationForData(Modulation data_modulation) {
    return ofdm_link_adaptation::isCoherentModulation(data_modulation)
        ? Modulation::QPSK
        : Modulation::DQPSK;
}

inline bool seqBefore(uint16_t a, uint16_t b) {
    return a != b && static_cast<uint16_t>(b - a) < 0x8000;
}

} // namespace protocol
} // namespace ultra
