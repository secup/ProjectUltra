#pragma once

// The receiver's analytic filter: every rx front end turns the sound card's real samples into the
// analytic signal through it, and sync's meters (the chirp's level, the gaps' noise) read what it
// passes. Image rejection far below any noise floor, with a transition below the chirp's 300 Hz
// edge.

#include "dsp/analytic.hpp"

namespace ultra::rx {

inline constexpr dsp::AnalyticDesign kReceiverAnalytic{.transition_hz = 100.0, .stopband_db = 60.0};

}  // namespace ultra::rx
