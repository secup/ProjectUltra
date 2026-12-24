#pragma once

// The heard audio, drawn: its level, its spectrum and its waterfall (docs/design/app.md, The
// waterfall).

#include <cstdint>
#include <memory>
#include <vector>

#include "app/gui/desk.hpp"
#include "app/gui/waterfall_image.hpp"

struct SDL_Renderer;
struct SDL_Texture;

namespace ultra::app::gui {

class WaterfallPanel {
   public:
    // Inside the caller's panel, as large as that is. `renderer` is the window's, which outlives
    // this.
    void draw(const Desk& desk, SDL_Renderer* renderer);
    // Unless the operator hid the picture: its title and the level stay.
    bool shown() const { return shown_; }
    void show(bool shown) { shown_ = shown; }

   private:
    struct Destroy {
        void operator()(SDL_Texture* texture) const;
    };
    // The waterfall in the display's own pixels, a row of them this many lines of time.
    struct Raster {
        int width = 0;
        int rows = 0;
        double lines_per_row = 0.0;
        friend bool operator==(const Raster&, const Raster&) = default;
    };

    void title(const Desk& desk);
    void paint(const Spectrum& spectrum, const Raster& raster, SDL_Renderer* renderer);

    // A ring of rows, newest upwards, held twice over: any raster_.rows of them in time's order
    // lie together.
    std::unique_ptr<SDL_Texture, Destroy> texture_;
    Raster raster_;
    std::uint64_t painted_ = 0;  // rows so far; row r shows line r * lines_per_row
    std::vector<Rgba> row_;
    bool shown_ = true;
};

}  // namespace ultra::app::gui
