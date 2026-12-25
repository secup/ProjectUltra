#pragma once

// What Hamlib is told before it opens a radio, by its own names for the settings.

#include <string>
#include <vector>

#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

struct LinkSetting {
    std::string name;
    std::string value;
    bool needed = true;  // false: a Hamlib without the setting never did what it switches off
};

// `path`: the port as Hamlib opens it, empty where there is none. Both lines of a serial port are
// named, but for the one that keys (Hamlib lowers that itself) and an RTS the handshake moves.
std::vector<LinkSetting> linkSettings(const RadioConfig& config, const RadioModel& model,
                                      const std::string& path);

}  // namespace ultra::rig
