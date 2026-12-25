#pragma once

// How far the call's transfer is, and how long the next one should take (docs/design/app.md,
// Progress).

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

// What the call moves and, while nothing does, what the next one would take.
void drawTransfer(const Desk& desk);

}  // namespace ultra::app::gui
