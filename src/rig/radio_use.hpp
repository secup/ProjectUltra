#pragma once

// What the radio may be asked while the station works (docs/design/rig.md, When the radio is
// asked). One rule for every frontend.

#include <chrono>
#include <cstdint>

#include "engine/station_core.hpp"
#include "session/call_types.hpp"

namespace ultra::rig {

enum class RadioUse : std::uint8_t {
    Station,  // the station's alone: a call, a frame on its way in, something left to send
    Soon,     // idle, but a caller is answered at once: kAnswerRoom after the station last said so
    Free,     // idle, and no caller is answered sooner than a command takes
};

// From the last moment a station is idle to the key-up of its soonest answer, on either band: a
// short call's, from a station with no delays of its own. The least measured is 0.94 s.
inline constexpr std::chrono::milliseconds kAnswerRoom{900};

// Any thread. `answering`: what the frontend last gave the station (StationCore::takeCalls).
RadioUse radioUse(const engine::StationCore& station, session::Answering answering);

}  // namespace ultra::rig
