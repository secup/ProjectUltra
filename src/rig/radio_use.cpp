#include "rig/radio_use.hpp"

#include "engine/station_core.hpp"
#include "engine/station_status.hpp"
#include "session/call_types.hpp"

namespace ultra::rig {

RadioUse radioUse(const engine::StationCore& station) {
    const engine::StationStatus now = station.status();
    const bool waits = now.frequency && now.frequency->waiting_since;
    if (now.call != session::CallState::Idle || now.receiving || waits || !station.settled())
        return RadioUse::Station;
    return now.answering == session::Answering::Automatic ? RadioUse::Soon : RadioUse::Free;
}

}  // namespace ultra::rig
