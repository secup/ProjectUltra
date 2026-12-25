#pragma once

// What the station hears and sends: the input's level, the waterfall and, beside it, the
// constellation (docs/design/app.md, The waterfall and The constellation).

#include "app/gui/constellation_panel.hpp"
#include "app/gui/desk.hpp"
#include "app/gui/waterfall_panel.hpp"

namespace ultra::app::gui {

class HeardPanel {
   public:
    // Inside the caller's panel, as large as that is. `renderer` is the window's, which outlives
    // this.
    void draw(const Desk& desk, SDL_Renderer* renderer);
    // Unless the operator hid the pictures: the title and the level stay.
    bool shown() const { return shown_; }
    void show(bool shown) { shown_ = shown; }

   private:
    void title(const Desk& desk);

    WaterfallPanel waterfall_;
    ConstellationPanel constellation_;
    bool shown_ = true;
};

}  // namespace ultra::app::gui
