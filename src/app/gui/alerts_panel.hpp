#pragma once

// What must not wait: a radio that may be transmitting on its own comes above everything else
// (docs/design/app.md, Keying).

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

void drawAlerts(Desk& desk);

}  // namespace ultra::app::gui
