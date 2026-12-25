#include "app/gui/settings_faults.hpp"

#include <algorithm>
#include <string_view>
#include <vector>

namespace ultra::app::gui {

namespace {

// The page that shows a setting, by its name in the file.
SettingsPage pageOf(std::string_view setting) {
    constexpr std::array kStation{"callsign", "answering", "keep_open", "bandwidth_hz"};
    constexpr std::array kSound{"capture",  "playback",         "input_channel",
                                "tx_level", "input_latency_ms", "output_latency_ms"};
    const auto on = [setting](const auto& names) {
        return std::ranges::find(names, setting) != names.end();
    };
    if (on(kStation)) return SettingsPage::Station;
    if (on(kSound)) return SettingsPage::Audio;
    if (setting.starts_with("duty_") || setting.starts_with("recording"))
        return SettingsPage::Limits;
    if (setting.starts_with("monitor_")) return SettingsPage::Monitor;
    if (setting.starts_with("host_")) return SettingsPage::Tnc;
    return SettingsPage::Radio;
}

}  // namespace

PageFaults faultsIn(const OperatorSettings& settings) {
    PageFaults faults;
    std::string error;
    std::vector<std::string> fields;
    if (checkSettings(settings, error, {}, &fields)) {
        // Listening asks for its input itself.
        OperatorSettings listening = settings;
        if (listening.capture.empty()) listening.capture = "any";
        if (planMonitor(listening, error, {}, &fields) && planHost(settings, error, {}, &fields))
            return faults;
    }
    for (const std::string& field : fields)
        faults.at(indexOf(pageOf(field))) = error;
    return faults;
}

}  // namespace ultra::app::gui
