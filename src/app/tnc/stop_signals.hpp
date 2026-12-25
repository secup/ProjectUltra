#pragma once

// The operator's and the system's word to end, for a program with no window.

#include <cstdint>

namespace ultra::app::tnc {

enum class Stop : std::uint8_t { No, Orderly, AtOnce };

// From now on Ctrl+C asks for an orderly end, and a second one, the end of the terminal or of the
// session and the system's request to end for one at once.
void watchStopSignals();
Stop stopAsked();
// The radio is released and nothing is left to do. Where the system ends the program as soon as
// its request is answered, the answer waits for this.
void stopDone();

}  // namespace ultra::app::tnc
