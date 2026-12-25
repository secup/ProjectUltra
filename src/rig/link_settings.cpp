#include "rig/link_settings.hpp"

#include <string>
#include <vector>

#include "rig/radio_config.hpp"
#include "rig/radio_models.hpp"

namespace ultra::rig {

namespace {

const char* pttTypeOf(RadioKeying keying, const RadioModel& model) {
    switch (keying) {
        case RadioKeying::Cat:
            return nullptr;  // the model's own
        case RadioKeying::Rts:
            return "RTS";
        case RadioKeying::Dtr:
            return "DTR";
        case RadioKeying::Elsewhere:
            // Never sent a PTT command, but asked whether it transmits. A model that keys by a
            // line would have that line moved.
            return model.keys_by_cat ? nullptr : "None";
    }
    return nullptr;
}

}  // namespace

std::vector<LinkSetting> linkSettings(const RadioConfig& config, const RadioModel& model,
                                      const std::string& path) {
    std::vector<LinkSetting> settings;
    if (!path.empty()) settings.push_back({.name = "rig_pathname", .value = path});
    if (const char* ptt = pttTypeOf(config.keying, model))
        settings.push_back({.name = "ptt_type", .value = ptt});
    if (model.port == RadioPort::Serial) {
        if (config.baud > 0)
            settings.push_back({.name = "serial_speed", .value = std::to_string(config.baud)});
        // Outside Windows the system raises both as the port opens, and Hamlib leaves them so
        // unless told: a radio whose menu keys it by either would transmit, whatever CAT says.
        const char* idle = config.cat_lines == CatLines::High ? "ON" : "OFF";
        if (config.keying != RadioKeying::Rts && !holdsRts(model))
            settings.push_back({.name = "rts_state", .value = idle});
        if (config.keying != RadioKeying::Dtr)
            settings.push_back({.name = "dtr_state", .value = idle});
    }
    settings.push_back({.name = "timeout_retry", .value = "0", .needed = false});
    settings.push_back({.name = "retry", .value = "0"});
    // No thread of Hamlib's own asks the radio anything, and no answer is an old one. In this
    // order: the poll interval sets the cache's time too.
    settings.push_back({.name = "poll_interval", .value = "0"});
    settings.push_back({.name = "cache_timeout", .value = "0"});
    return settings;
}

}  // namespace ultra::rig
