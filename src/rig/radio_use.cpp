#include "rig/radio_use.hpp"

#include "engine/station_core.hpp"
#include "engine/station_status.hpp"
#include "session/call_types.hpp"

namespace ultra::rig {

RadioUse radioUse(const engine::StationCore& station, session::Answering answering) {
    const engine::StationStatus now = station.status();
    if (now.call != session::CallState::Idle || now.receiving || !station.settled())
        return RadioUse::Station;
    return answering == session::Answering::Automatic ? RadioUse::Operator : RadioUse::Free;
}

}  // namespace ultra::rig
