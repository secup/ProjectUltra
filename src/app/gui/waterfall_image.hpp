#pragma once

// The waterfall's pixels, with no window: a spectrum's levels between its lines and bins, in
// colours that grow lighter at every step (docs/design/app.md, The waterfall).

#include <array>
#include <cstdint>
#include <span>

#include "app/spectrum.hpp"

namespace ultra::app::gui {

using Rgba = std::array<std::uint8_t, 4>;

// The levels the colours run over, in dB over the noise floor; past either end they stay.
inline constexpr float kDarkestDb = -3.0F;
inline constexpr float kLightestDb = 33.0F;
// Where a level lies between them, 0 to 1.
float brightnessOf(float level_db);

// Dark blue through grey to yellow: the order reads without telling red from green.
Rgba levelColour(float level_db);

// The station's own transmission: a colour no level has.
inline constexpr Rgba kDeafColour{74, 28, 30, 255};

// A row of pixels across 0 Hz to kSpectrumTopHz as the spectrum was at `line`, whole or between
// two. A line not made yet, or no longer kept, is as dark as no signal.
void paintRow(const Spectrum& spectrum, double line, std::span<Rgba> pixels);

}  // namespace ultra::app::gui
