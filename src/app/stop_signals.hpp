#pragma once

// The operator's and the system's word to end, for a program with no window.

#include <cstdint>

namespace ultra::app {

enum class Stop : std::uint8_t { No, Orderly, AtOnce };

// From now on the first signal asks for an orderly end and the second for one at once: Ctrl+C, the
// end of the terminal or of the session, and the system's request to end, all alike. A closed
// Windows console asks for both by itself, 2.5 s apart, for the system then ends the program
// within some seconds.
void watchStopSignals();
Stop stopAsked();
// What every signal does.
void askToStop();
// The radio is released and nothing is left to do. Where the system ends the program as soon as
// its request is answered, the answer waits for this.
void stopDone();

}  // namespace ultra::app
