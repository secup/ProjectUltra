#pragma once

// What the header says in large letters, and the detail under it, in the room the controls and the
// radio's dial leave.

#include <string>

namespace ultra::app::gui {

struct Title {
    std::string text;
    std::string detail;  // empty: nothing
};

// `room` pixels wide, and no higher than the header whatever it says.
void drawTitle(const Title& title, float room);

}  // namespace ultra::app::gui
