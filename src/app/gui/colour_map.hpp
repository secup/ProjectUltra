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
// Dark red to light orange, as ordered: what the station sends. No two colours of the maps look
// alike, to a reader who cannot tell red from green either; a paler orange would (app.md).
Rgba sentColourOf(float brightness);

}  // namespace ultra::app::gui
