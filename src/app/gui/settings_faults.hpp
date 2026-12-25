#pragma once

// The settings window's pages, and which of them holds what the station refuses.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "app/operator_settings.hpp"

namespace ultra::app::gui {

enum class SettingsPage : std::uint8_t { Station, Audio, Radio, Limits, Monitor, Tnc };
inline constexpr std::array kSettingsPages{SettingsPage::Station, SettingsPage::Audio,
                                           SettingsPage::Radio,   SettingsPage::Limits,
                                           SettingsPage::Monitor, SettingsPage::Tnc};
constexpr std::size_t indexOf(SettingsPage page) {
    return static_cast<std::size_t>(page);
}

// By page, the first thing that keeps `settings` from being kept (checkSettings, the
// monitor's and the TNC's), on every page that has a part in it: the sound's latencies and the
// radio's times share one limit. Empty: nothing there.
using PageFaults = std::array<std::string, kSettingsPages.size()>;
PageFaults faultsIn(const OperatorSettings& settings);

}  // namespace ultra::app::gui
