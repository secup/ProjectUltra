// What a station's settings must hold before it is built (station_core.hpp, validStationSettings).

#include "engine/station_core.hpp"

namespace ultra::engine {

bool validStationSettings(const StationSettings& settings) {
    const DecodeCosts& costs = settings.decode_costs;
    return costs.read_bound >= 0 && costs.reread_bound >= 0 && settings.decode_bound >= 0 &&
           settings.decode_bound >= costs.read_bound;
}

}  // namespace ultra::engine
