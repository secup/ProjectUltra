#pragma once

// robust_fer --control, a call frame or a noise-only listening window.

#include <span>
#include <string>

namespace ultra::robustfer {

int controlSweep(std::span<const std::string> args);
int controlSelfTest();
int shortSweep(std::span<const std::string> args);
void checkShortSweep();
// --control short-chirp: frame 3 behind each chirp, on rows of its own.
int chirpSweep(std::span<const std::string> args);

}  // namespace ultra::robustfer
