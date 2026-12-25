#pragma once

// The waterfall's pixels, with no window: a spectrum's levels between its lines and bins, in
// colours that grow lighter at every step (docs/design/app.md, The waterfall).

#include <span>

#include "app/gui/colour_map.hpp"
#include "app/spectrum.hpp"

namespace ultra::app::gui {

// The levels the colours run over, in dB over the noise floor; past either end they stay.
inline constexpr float kDarkestDb = -3.0F;
inline constexpr float kLightestDb = 33.0F;
// Where a level lies between them, 0 to 1.
float brightnessOf(float level_db);

Rgba levelColour(float level_db);

// The same for what the station sends, against a carrier at its peak: OFDM that fills the wide band
// lies near the middle, a chirp near the top.
inline constexpr float kDarkestSentDb = -45.0F;
inline constexpr float kLightestSentDb = -5.0F;
Rgba sentLevelColour(float level_db);

// While the radio hears nothing and nothing is sent: a colour no level has.
inline constexpr Rgba kDeafColour{74, 28, 30, 255};

// A row of pixels across 0 Hz to kSpectrumTopHz as the spectrum was at `line`, whole or between
// two. A line not made yet, or no longer kept, is as dark as no signal.
void paintRow(const Spectrum& spectrum, double line, std::span<Rgba> pixels);

}  // namespace ultra::app::gui
