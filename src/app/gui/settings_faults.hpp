#pragma once

// The settings window's pages, and which of them holds what the station refuses.

#include <array>
#include <cstddef>
#include <cstdint>
#include <string>

#include "app/operator_settings.hpp"

namespace ultra::app::gui {

enum class SettingsPage : std::uint8_t { Station, Sound, Radio, Limits, Monitor };
inline constexpr std::array kSettingsPages{SettingsPage::Station, SettingsPage::Sound,
                                           SettingsPage::Radio, SettingsPage::Limits,
                                           SettingsPage::Monitor};
constexpr std::size_t indexOf(SettingsPage page) {
    return static_cast<std::size_t>(page);
}

// By page, why no station may run on what it says; empty: nothing is wrong there. What is wrong
// only between two pages is the radio's: its times are what the sound's latencies add to. A
// callsign not entered yet is no fault: one who only listens has none.
using PageFaults = std::array<std::string, kSettingsPages.size()>;
PageFaults faultsIn(const OperatorSettings& settings);

}  // namespace ultra::app::gui
