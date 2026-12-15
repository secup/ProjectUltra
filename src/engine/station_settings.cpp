// What a station's settings must hold before it is built (station_core.hpp, validStationSettings),
// and the read budget they give its OFDM bursts.

#include <algorithm>
#include <optional>

#include "base/sample_time.hpp"
#include "engine/data_geometry.hpp"
#include "engine/data_reducers.hpp"
#include "engine/ofdm_wishes.hpp"
#include "engine/station_core.hpp"
#include "phy/ofdm_evidence.hpp"
#include "rate/ofdm_controller.hpp"
#include "rx/read_budget.hpp"

namespace ultra::engine {

bool validStationSettings(const StationSettings& settings) {
    const DecodeCosts& c = settings.decode_costs;
    // The bound covers one first read of every modem: a burst's last frame always gets its first.
    bool costs_valid = c.ofdm.read >= 0 && c.ofdm.reread >= 0;
    SampleTime first_read = c.ofdm.read;
    for (const rx::RobustReadCosts& row : c.robust) {
        costs_valid = costs_valid && row.read >= 0 && row.pass >= 0;
        first_read = std::max(first_read, row.read);
    }
    if (!costs_valid || settings.decode_bound < first_read) return false;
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

rx::ReadBudget readBudget(const StationSettings& settings) {
    return {.decode_bound = settings.decode_bound,
            .ofdm = settings.decode_costs.ofdm,
            .robust = settings.decode_costs.robust};
}

}  // namespace ultra::engine
