#pragma once

// What the radio may be asked while the station works (docs/design/rig.md, When the radio is
// asked). One rule for every frontend.

#include <cstdint>

#include "engine/station_core.hpp"
#include "session/call_types.hpp"

namespace ultra::rig {

enum class RadioUse : std::uint8_t {
    Station,   // the station's alone: a call, a frame on its way in, something left to send
    Operator,  // idle, but a caller would be answered at once: only what the operator asks for
    Free,      // idle, and no caller is answered sooner than a command takes
};

// Any thread. `answering`: what the frontend last gave the station (StationCore::takeCalls).
RadioUse radioUse(const engine::StationCore& station, session::Answering answering);

}  // namespace ultra::rig
