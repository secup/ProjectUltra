#pragma once

// station_live's command line, read and checked before any device is touched: a malformed or
// misspelt option must never leave a station answering calls, and every timing must fit the wire
// and the protocol's answer envelope.

#include <optional>
#include <string>
#include <vector>

#include "app/operator_settings.hpp"
#include "wire/station.hpp"

namespace ultra::live {

struct Plan {
    // What to print or check instead of going on the air: at most one.
    bool version = false;
    bool list = false;
    bool radios = false;
    bool self_test = false;
    app::StationPlan station;
    std::optional<wire::Callsign> call;
    bool keep_open = false;
    double seconds = 120.0;
};

// The plan, or none and `error`.
std::optional<Plan> planOf(const std::vector<std::string>& args, std::string& error);

// The checks of planOf; failures to stderr. Returns how many failed.
int selfTest();

}  // namespace ultra::live
