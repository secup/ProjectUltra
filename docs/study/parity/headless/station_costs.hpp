#pragma once

// What each v2 station's own computing takes in a comparison. The v1 station runs synchronously
// and pays nothing.
#include <algorithm>
#include <array>
#include <stdexcept>
#include <string_view>

#include "engine/station_settings.hpp"

namespace ultra::parity {

struct CostProfile {
    std::string_view name;
    engine::DecodeCosts decode{};
    engine::RenderCosts render{};
};

// The slowest supported station, or one that computes in no time, as v1's does here.
inline constexpr std::array<CostProfile, 2> kCostProfiles{
    {{.name = "slowest",
      .decode = engine::kSlowestStationDecodeCosts,
      .render = engine::kSlowestStationRenderCosts},
     {.name = "free"}}};

inline const CostProfile* costProfile(std::string_view name) {
    const auto found = std::ranges::find(kCostProfiles, name, &CostProfile::name);
    return found == kCostProfiles.end() ? nullptr : &*found;
}

inline void setCosts(engine::StationSettings& station, const CostProfile& profile) {
    station.decode_costs = profile.decode;
    station.decode_bound = profile.decode.ofdm.read;
    station.render_costs = profile.render;
}

inline bool runsAt(const engine::StationSettings& station, const CostProfile& profile) {
    const auto same = [](const rx::RobustReadCosts& a, const rx::RobustReadCosts& b) {
        return a.read == b.read && a.pass == b.pass;
    };
    const auto& actual = station.decode_costs;
    const auto& wanted = profile.decode;
    const engine::StationSettings shared{};  // what no profile changes
    return station.threading == shared.threading &&
           station.frame_render_bound == shared.frame_render_bound &&
           station.render_bound == shared.render_bound && actual.ofdm.read == wanted.ofdm.read &&
           actual.ofdm.reread == wanted.ofdm.reread &&
           std::ranges::equal(actual.robust, wanted.robust, same) &&
           station.decode_bound == wanted.ofdm.read &&
           station.render_costs.frame == profile.render.frame && !station.render_costs.stall;
}

// The requested profile's name, for the record, once both stations are really set to it.
inline std::string_view checkedCosts(const engine::StationSettings& caller,
                                     const engine::StationSettings& peer,
                                     const CostProfile& requested) {
    if (runsAt(caller, requested) && runsAt(peer, requested)) return requested.name;
    throw std::runtime_error("unexpected v2 station costs");
}

}  // namespace ultra::parity
