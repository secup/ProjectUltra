#include "app/gui/settings_faults.hpp"

#include <algorithm>

namespace ultra::app::gui {

namespace {

// Settings a station runs on but for what `page` shows, which is as in `s`.
OperatorSettings onlyFrom(SettingsPage page, const OperatorSettings& s) {
    OperatorSettings only;
    switch (page) {
        case SettingsPage::Station:
            only.callsign = s.callsign;
            only.band = s.band;
            only.answering = s.answering;
            only.keep_open = s.keep_open;
            break;
        case SettingsPage::Sound:
            only.capture = s.capture;
            only.playback = s.playback;
            only.tx_level = s.tx_level;
            only.input_latency_ms = s.input_latency_ms;
            only.output_latency_ms = s.output_latency_ms;
            break;
        case SettingsPage::Radio:
            only.ptt = s.ptt;
            only.vox_attack_ms = s.vox_attack_ms;
            only.vox_hang_ms = s.vox_hang_ms;
            only.command_latency_ms = s.command_latency_ms;
            only.tx_delay_ms = s.tx_delay_ms;
            only.ptt_tail_ms = s.ptt_tail_ms;
            only.rx_recovery_ms = s.rx_recovery_ms;
            break;
        case SettingsPage::Limits:
            only.duty_window_min = s.duty_window_min;
            only.duty_limit_pct = s.duty_limit_pct;
            only.duty_longest_s = s.duty_longest_s;
            only.recording = s.recording;
            only.recording_folder = s.recording_folder;
            break;
        case SettingsPage::Monitor:
            only.monitor_save = s.monitor_save;
            only.monitor_folder = s.monitor_folder;
            only.monitor_mb_a_day = s.monitor_mb_a_day;
            break;
    }
    return only;
}

// Empty: a station runs on them, and the monitor, once it has an input: listening asks for that.
std::string faultOf(OperatorSettings settings) {
    std::string error;
    if (!checkSettings(settings, error)) return error;
    if (settings.capture.empty()) settings.capture = "any";
    return planMonitor(settings, error) ? std::string{} : error;
}

}  // namespace

PageFaults faultsIn(const OperatorSettings& settings) {
    PageFaults faults;
    for (const SettingsPage page : kSettingsPages)
        faults.at(indexOf(page)) = faultOf(onlyFrom(page, settings));
    if (std::ranges::all_of(faults, &std::string::empty))
        faults.at(indexOf(SettingsPage::Radio)) = faultOf(settings);
    return faults;
}

}  // namespace ultra::app::gui
