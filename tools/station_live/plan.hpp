#pragma once

// station_live's command line, read and checked before any device is touched: a malformed or
// misspelt option must never leave a station answering calls, and every timing must fit the wire
// and the protocol's answer envelope.

#include <optional>
#include <string>
#include <vector>

#include "audio/sound_card.hpp"
#include "engine/station_core.hpp"

namespace ultra::live {

struct Plan {
    bool list = false;
    bool self_test = false;
    engine::StationSettings settings;  // Threads, VOX
    std::optional<wire::Callsign> call;
    audio::SoundCardConfig card;
    double seconds = 120.0;
};

// The plan, or none and `error`.
std::optional<Plan> planOf(const std::vector<std::string>& args, std::string& error);

// The checks of planOf; failures to stderr. Returns how many failed.
int selfTest();

}  // namespace ultra::live
