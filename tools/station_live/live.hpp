#pragma once

// station_live's run: one StationCore on the sound card and radio of a machine, its events printed
// as they come (docs/design/tools.md, station_live).

#include "app/card.hpp"
#include "station_live/plan.hpp"

namespace ultra::live {

// The program's exit code: 0 when the station heard throughout and ended cleanly.
int live(const Plan& plan, const app::Machine& machine);

}  // namespace ultra::live
