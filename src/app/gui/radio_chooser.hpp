#pragma once

// The settings form's rows on the radio that CAT reaches: which it is, found by typing a part of
// its name, and how. Only the rows that this radio has are shown.

#include <string>
#include <vector>

#include "app/operator_settings.hpp"

namespace ultra::rig {
struct RadioModel;
}

namespace ultra::app::gui {

class RadioChooser {
   public:
    // In an open form. `ports`: this computer's serial ports.
    void draw(OperatorSettings& draft, const std::vector<std::string>& ports);

   private:
    void models(OperatorSettings& draft, const rig::RadioModel* chosen);
    std::string search_;
};

// The one of the settings; null for none, or a text that names none.
const rig::RadioModel* radioOf(const OperatorSettings& settings);

// The row under Timing on the serial lines that do not key; none for a radio without any.
void drawCatLines(OperatorSettings& draft);

}  // namespace ultra::app::gui
