#pragma once

// The profile every v2 control frame rides, whatever the data rung (INV-AIRTIME-001 prices frames
// with it): OFDM control (descriptors, ACK/MODE_CHANGE/DISCONNECT frames) on coherent QPSK R1/4 -
// the same receiver family as the coherent data, robust R1/4 LDPC; MC-DPSK control and the
// handshake (CONNECT/CONNECT_ACK) on DBPSK R1/4 at the session's one baud, which the peer's
// default control decoder always reads (a CONNECT_ACK at the data constellation stranded the
// initiator).

#include "ultra/types.hpp"

namespace ultra::control_profile {

struct Profile {
    Modulation modulation;
    CodeRate rate;
};

inline constexpr Profile kOfdm{Modulation::QPSK, CodeRate::R1_4};
inline constexpr Profile kMcDpsk{Modulation::DBPSK, CodeRate::R1_4};

}  // namespace ultra::control_profile
