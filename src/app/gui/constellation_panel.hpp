#pragma once

// The OFDM constellation being received, drawn as a square (docs/design/app.md, The constellation).

#include <string>

#include "app/gui/constellation_image.hpp"
#include "app/gui/texture.hpp"
#include "app/received_constellation.hpp"

namespace ultra::app::gui {

class ConstellationPanel {
   public:
    // A square of `side` points at the cursor; with no member it says `none` (noMemberText).
    // `renderer` is the window's, which outlives this.
    void draw(const ReceivedConstellation& received, const std::string& none, float side,
              SDL_Renderer* renderer);

   private:
    ConstellationImage image_;
    Texture texture_;
    int pixels_ = 0;  // the texture's side
};

}  // namespace ultra::app::gui
