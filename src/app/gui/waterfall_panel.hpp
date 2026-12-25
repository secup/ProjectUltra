#pragma once

// The audio heard and sent, drawn: its spectrum and its waterfall (docs/design/app.md, The
// waterfall).

#include <cstdint>
#include <imgui.h>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/texture.hpp"
#include "app/gui/waterfall_image.hpp"

namespace ultra::app::gui {

class WaterfallPanel {
   public:
    // As large as `room`, at the cursor. `renderer` is the window's, which outlives this.
    void draw(const Desk& desk, const ImVec2& room, SDL_Renderer* renderer);
    // How much of the room's height goes to the frequencies under the picture.
    static float scaleHeight();

   private:
    // The waterfall in the display's own pixels, a row of them this many lines of time.
    struct Raster {
        int width = 0;
        int rows = 0;
        double lines_per_row = 0.0;
        friend bool operator==(const Raster&, const Raster&) = default;
    };

    void paint(const Spectrum& spectrum, const Raster& raster, SDL_Renderer* renderer);

    // A ring of rows, newest upwards, held twice over: any raster_.rows of them in time's order
    // lie together.
    Texture texture_;
    Raster raster_;
    std::uint64_t painted_ = 0;  // rows so far; row r shows line r * lines_per_row
    std::vector<Rgba> row_;
};

}  // namespace ultra::app::gui
