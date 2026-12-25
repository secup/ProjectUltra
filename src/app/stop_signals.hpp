#pragma once

// The operator's and the system's word to end, for a program with no window.

#include <chrono>
#include <cstdint>

namespace ultra::app {

enum class Stop : std::uint8_t { No, Orderly, AtOnce };

// How long the system waits for a program it asked to end, less the time to release the radio: a
// service manager kills it after 20 s, Windows some 5 s after its console was closed.
inline constexpr std::chrono::milliseconds kSystemWaits{15'000};
inline constexpr std::chrono::milliseconds kConsoleWaits{2'500};

// From now on the first signal asks for an orderly end and the second for one at once. After
// Ctrl+C that is the operator's to say. A first one that no operator gave (SIGTERM, SIGHUP, a
// closed Windows console) counts as the second once the system's patience is over.
void watchStopSignals();
Stop stopAsked();
// What a signal does: the operator's, and the system's, which waits for `patience`.
void askToStop();
void askToStop(std::chrono::milliseconds patience);
// The radio is released and nothing is left to do. Where the system ends the program as soon as
// its request is answered, the answer waits for this.
void stopDone();

}  // namespace ultra::app
