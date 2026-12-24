#pragma once

// The constellation's pixels, with no window: its density between the cells, before it becomes
// colours, one value for each of the display's pixels (docs/design/app.md, The constellation).

#include <array>
#include <cstddef>
#include <span>
#include <vector>

#include "app/gui/colour_map.hpp"

namespace ultra::app::gui {

class ConstellationImage {
   public:
    ConstellationImage();

    // `density`: ReceivedConstellation's, over all of `side` x `side` pixels.
    void paint(std::span<const float> density, std::size_t side);
    // A thin light ring over it, its lengths in pixels, its edges smooth wherever its centre falls.
    void ring(float x, float y, float radius, float width);
    // Row by row from the top.
    std::span<const Rgba> pixels() const { return pixels_; }

   private:
    // The cells along one axis that a pixel is made of, and their weights.
    struct Blend {
        std::array<std::size_t, 4> cell;
        std::array<float, 4> weight;
    };
    void plan(std::size_t side);

    std::vector<Rgba> colours_;  // by a density's square root, evenly
    std::vector<Blend> blends_;  // each pixel's, across as down
    std::vector<float> across_;  // the density's rows, each as wide as the picture
    std::vector<float> row_;
    std::vector<Rgba> pixels_;
};

}  // namespace ultra::app::gui
