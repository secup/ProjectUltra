// What a station's settings must hold before it is built (station_core.hpp, validStationSettings),
// and the read budget they give its OFDM bursts.

#include <algorithm>
#include <optional>

#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_core.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"

namespace ultra::engine {

bool validStationSettings(const StationSettings& settings) {
    const DecodeCosts& c = settings.decode_costs;
    const bool costs_valid = c.read_bound >= 0 && c.reread_bound >= 0 && c.robust_read_bound >= 0 &&
                             c.robust_pass_bound >= 0;
    if (!costs_valid || settings.decode_bound < std::max(c.read_bound, c.robust_read_bound))
        return false;
    if (!validScriptedWishes(settings.scripted_ofdm_wishes)) return false;
    if (!settings.ofdm_rate) return true;
    // rate's own check, on inputs otherwise valid: the engine keeps no copy of its rules.
    const rate::OfdmReducer* reducer = DataReducers::shared().reducerFor(kDataOfdmGeometry);
    if (reducer == nullptr) return false;
    rate::PerOfdmRung full_rate{};
    full_rate.fill(1.0);
    return rate::OfdmController::make(*reducer, {.geometry = kDataOfdmGeometry,
                                                 .first = phy::kOfdmDataRungs.front(),
                                                 .full_rate = full_rate,
                                                 .policy = *settings.ofdm_rate})
        .has_value();
}

rx::OfdmReadBudget readBudget(const StationSettings& settings) {
    return {.decode_bound = settings.decode_bound,
            .costs = {.read = settings.decode_costs.read_bound,
                      .reread = settings.decode_costs.reread_bound}};
}

}  // namespace ultra::engine
