#pragma once

// One drawn frame's pixels, and whether two frames show the same (docs/design/app.md, The window).

#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

namespace ultra::app::gui {

struct Frame {
    int width = 0;
    int height = 0;
    float scale = 1.0F;                 // pixels to a point
    std::string renderer{};             // SDL's name for what drew it
    std::vector<std::uint32_t> pixels;  // 0xAARRGGBB, row by row
};

// Direct3D 9, by SDL's name for it: on a real computer it drew the right picture, and the window on
// the screen stayed black.
bool mayStayBlack(std::string_view renderer);

bool isOneColour(const Frame& frame);

// The share of the picture's areas, 24 across and 18 down, whose mean colours differ visibly: 0 for
// the same picture drawn by two renderers, whose letters' edges may differ; 1 for two frames of
// different sizes.
double differingShare(const Frame& one, const Frame& other);

}  // namespace ultra::app::gui
