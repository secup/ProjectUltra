#pragma once

// The switch between the station and the monitor, and what the header says while the window
// monitors (docs/design/monitor.md, The window).

#include <string>

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

inline constexpr float kModeWidth = 7.0F;  // the switch's, in text heights

// "Station" over "Monitor", as high as the header. A change that is refused says why.
void drawModeSwitch(Desk& desk);

// The header's two lines.
std::string monitorHeadline(const Monitoring& monitoring);
std::string monitorDetail(const Monitoring& monitoring);
// In the place of the station's controls; true when the operator wants the settings.
bool drawMonitorControls(Desk& desk);
// What went wrong with the listening, as strips.
void drawMonitorWarnings(const Monitoring& monitoring);

}  // namespace ultra::app::gui
