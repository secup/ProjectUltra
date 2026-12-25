#pragma once

// What ultra_tnc runs once its settings file is there: the station, the host's session and their
// server, until a signal or a fault ends them (docs/design/app.md, The TNC).

#include <filesystem>
#include <optional>
#include <string>

#include "app/card.hpp"
#include "app/operator_settings.hpp"

namespace ultra::app::tnc {

struct Setup {
    OperatorSettings settings;
    HostPlan host;
};

// The file's settings, if a station can run on them: a callsign may still be the host's to give.
std::optional<Setup> setupOf(const std::filesystem::path& file, std::string& error);

// Until the station is off for good and its radio released. Empty after a stop that was asked for,
// else why it ended.
std::string runProgram(const Setup& setup, const std::filesystem::path& file,
                       const Machine& machine);

}  // namespace ultra::app::tnc
