#pragma once

// What a window without a callsign offers: a station of one's own, or only to listen, which needs
// none (docs/design/monitor.md, The window).

#include <optional>

#include "app/gui/desk.hpp"
#include "app/gui/settings_faults.hpp"

namespace ultra::app::gui {

// Over the rest of the window; the settings page the operator wants, if one.
std::optional<SettingsPage> drawFirstStart(Desk& desk);

}  // namespace ultra::app::gui
