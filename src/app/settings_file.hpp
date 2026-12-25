#pragma once

// The operator's settings on disk: one `name = value` a line, the same file for every frontend.

#include <filesystem>
#include <optional>
#include <string>

#include "app/operator_settings.hpp"

namespace ultra::app {

// Where every frontend keeps its settings unless it is told another file, and beside a settings
// file the callsigns the monitor remembers. Empty: the system names no place, or there is no file.
std::filesystem::path usualSettingsFile();
std::filesystem::path callsignsBeside(const std::filesystem::path& settings_file);

// The file's settings, a name it does not hold at its default; none, and `error` naming the line,
// for a file that cannot be read, an unknown or repeated name or a value that does not parse. A
// station out of range still loads, so the operator can put it right before starting.
// When supplied, source keeps the file and line of each value. Resolve both devices against
// the supplied list, or list locally only for numbered choices and leave names for the card to
// open.
std::optional<OperatorSettings> loadSettings(const std::filesystem::path& file, std::string& error,
                                             SettingsSource* source = nullptr,
                                             const audio::CardDevices* devices = nullptr);

// The commented defaults. Always refuses an existing file, even an empty one.
bool createSettings(const std::filesystem::path& file, std::string& error);

// Replaces the file whole (saveWhole), so a failure leaves the old one. False, and `error`, when it
// cannot, or when text contains a line break, a NUL or whitespace the reader would trim.
bool saveSettings(const OperatorSettings& settings, const std::filesystem::path& file,
                  std::string& error);

}  // namespace ultra::app
