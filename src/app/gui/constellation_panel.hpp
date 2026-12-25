#pragma once

// The OFDM constellation being received, drawn as a square (docs/design/app.md, The constellation).

#include "app/gui/constellation_image.hpp"
#include "app/gui/texture.hpp"
#include "app/received_constellation.hpp"

namespace ultra::app::gui {

class ConstellationPanel {
   public:
    // A square of `side` points at the cursor. `hears`: whether the radio does now, so that with no
    // member there is something to say of what it hears. `renderer` is the window's, which outlives
    // this.
    void draw(const ReceivedConstellation& received, bool hears, float side,
              SDL_Renderer* renderer);

   private:
    ConstellationImage image_;
    Texture texture_;
    int pixels_ = 0;  // the texture's side
};

}  // namespace ultra::app::gui
