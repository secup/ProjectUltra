#pragma once

// A picture this window paints itself, in the display's own pixels.

#include <memory>
#include <span>

#include "app/gui/colour_map.hpp"

struct SDL_Renderer;
struct SDL_Texture;

namespace ultra::app::gui {

struct DestroyTexture {
    void operator()(SDL_Texture* texture) const;
};
using Texture = std::unique_ptr<SDL_Texture, DestroyTexture>;

// Null when the system refuses it. `renderer` must outlive it.
Texture makeTexture(SDL_Renderer* renderer, int width, int height);
// Whole rows of it, from row `top` down.
void paintRows(SDL_Texture& texture, int top, int width, std::span<const Rgba> pixels);

// The largest whole number of the display's pixels in `length`, `per_point` of them to a point, as
// a length: a picture between two pixels would be blurred over both.
float wholePixels(float length, float per_point);

}  // namespace ultra::app::gui
