#pragma once

// The callsigns the monitor remembers, on disk: one a line, the least recently heard first. The
// operator can read it, add to it and take from it.

#include <filesystem>
#include <optional>
#include <span>
#include <string>
#include <vector>

#include "wire/station.hpp"

namespace ultra::app {

// The file's callsigns; none yet where there is no file. No value, and `error` naming the line, for
// a file that cannot be read or a line that is no callsign: such a file is the operator's to put
// right, not to be replaced.
std::optional<std::vector<wire::Callsign>> loadNames(const std::filesystem::path& file,
                                                     std::string& error);

// Replaces the file whole (saveWhole).
bool saveNames(std::span<const wire::Callsign> names, const std::filesystem::path& file,
               std::string& error);

}  // namespace ultra::app
