#pragma once

// The operator's settings on disk: one `name = value` a line, the same file for every frontend.

#include <filesystem>
#include <optional>
#include <string>

#include "app/operator_settings.hpp"

namespace ultra::app {

// The file's settings, a name it does not hold at its default; none, and `error` naming the line,
// for a file that cannot be read, an unknown or repeated name or a value that does not parse. A
// value parses here and is judged by planStation: a station out of range still loads, to be put
// right.
std::optional<OperatorSettings> loadSettings(const std::filesystem::path& file, std::string& error);

// Replaces the file whole: written beside it, then renamed over it, so a failure leaves the old
// one. False, and `error`, when it cannot, or when a text setting holds a line break.
bool saveSettings(const OperatorSettings& settings, const std::filesystem::path& file,
                  std::string& error);

}  // namespace ultra::app
