#pragma once

// The radio's dial in the window's header: its frequency and mode, and setting them
// (docs/design/app.md, The window).

#include <string>

#include "app/gui/desk.hpp"

namespace ultra::app::gui {

inline constexpr float kDialWidth = 14.0F;  // in text heights

class DialPanel {
   public:
    // Nothing without a radio on CAT, or before it said where it is.
    static bool shown(const Desk& desk);
    void draw(Desk& desk);

   private:
    void change(Desk& desk);
    std::string typed_;
    std::string mode_;  // Hamlib's name; empty: left as it is
};

}  // namespace ultra::app::gui
