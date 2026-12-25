#pragma once

// Answering calls: the operator's choice, and the stations that wait for their word
// (docs/design/app.md, Answering).

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

// Whether the station answers, asks or does neither, `width` wide.
void drawAnswering(Desk& desk, float width);
// A strip across the window for each station that waits; nothing while none does.
void drawCallers(Desk& desk);

}  // namespace ultra::app::gui
