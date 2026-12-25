#pragma once

// The colours the window's pictures share, so that they read as one: a brightness from 0 to 1 in
// colours that grow lighter at every step.

#include <array>
#include <cstdint>

namespace ultra::app::gui {

using Rgba = std::array<std::uint8_t, 4>;

// Dark blue through grey to yellow: the order reads without telling red from green. Past either
// end the colour stays.
Rgba colourOf(float brightness);

}  // namespace ultra::app::gui
