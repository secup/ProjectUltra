#pragma once

// The stations that call and wait for the operator's word (docs/design/app.md, Answering).

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

// A strip across the window for each station that waits; nothing while none does.
void drawCallers(Desk& desk);

}  // namespace ultra::app::gui
