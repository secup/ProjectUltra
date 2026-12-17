#pragma once

// robust_fer --control, a call frame or a noise-only listening window.

#include <span>
#include <string>

namespace ultra::robustfer {

int controlSweep(std::span<const std::string> args);
int controlSelfTest();
int shortSweep(std::span<const std::string> args);
void checkShortSweep();

}  // namespace ultra::robustfer
