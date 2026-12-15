// What a station's settings must hold before it is built (station_core.hpp, validStationSettings).

#include <algorithm>

#include "engine/station_core.hpp"

namespace ultra::engine {

bool validStationSettings(const StationSettings& settings) {
    const DecodeCosts& c = settings.decode_costs;
    const bool costs_valid = c.read_bound >= 0 && c.reread_bound >= 0 && c.robust_read_bound >= 0 &&
                             c.robust_pass_bound >= 0;
    return costs_valid && settings.decode_bound >= 0 &&
           settings.decode_bound >= std::max(c.read_bound, c.robust_read_bound);
}

}  // namespace ultra::engine
