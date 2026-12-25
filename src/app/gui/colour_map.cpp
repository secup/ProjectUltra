#include "app/gui/colour_map.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra::app::gui {

namespace {

constexpr std::array<std::array<float, 3>, 6> kStops{{
    {8, 12, 32},
    {12, 42, 98},
    {72, 84, 118},
    {134, 130, 118},
    {212, 186, 92},
    {255, 240, 150},
}};

}  // namespace

Rgba colourOf(float brightness) {
    const float at = std::clamp(brightness, 0.0F, 1.0F) * static_cast<float>(kStops.size() - 1);
    const auto below = std::min(static_cast<std::size_t>(at), kStops.size() - 2);
    const float part = at - static_cast<float>(below);
    Rgba colour{0, 0, 0, 255};
    for (std::size_t c = 0; c < 3; ++c)
        colour.at(c) = static_cast<std::uint8_t>(
            std::lround(std::lerp(kStops.at(below).at(c), kStops.at(below + 1).at(c), part)));
    return colour;
}

}  // namespace ultra::app::gui
