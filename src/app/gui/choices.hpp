#pragma once

// The choices both the window's header and its settings offer. True: another was chosen.

#include "base/band.hpp"
#include "session/call_control.hpp"

namespace ultra::app::gui {

bool chooseBand(Band& band, float width);
// Whether a station that calls is answered, asked about or neither.
bool chooseAnswering(session::Answering& answering, float width);
// Which channel of the sound input is heard; one past the second is offered once it is set.
bool chooseInputChannel(int& channel, float width);

}  // namespace ultra::app::gui
