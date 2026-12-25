#pragma once

// The pictures of gui_pictures that have files of their own.

#include "gui/picture_taker.hpp"

namespace ultra::app::gui {

// Calls the operator is asked about, and the keying of the radio.
void theOperatorsPart(Pictures& pictures);
// The monitor in the station's place, over a call between two others.
void theMonitor(Pictures& pictures);
// The radio on CAT, in the header and on its page of the settings.
void theRadio(Pictures& pictures);
// The settings window's pages; the last stays open.
void theSettings(Pictures& pictures);

}  // namespace ultra::app::gui
