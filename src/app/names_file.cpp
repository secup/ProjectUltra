#include "app/names_file.hpp"

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <system_error>

#include "app/contact_log.hpp"
#include "app/files.hpp"

namespace ultra::app {

std::optional<std::vector<wire::Callsign>> loadNames(const std::filesystem::path& file,
                                                     std::string& error) {
    std::vector<wire::Callsign> names;
    std::error_code unknown;
    if (!std::filesystem::exists(file, unknown) && !unknown) return names;
    std::ifstream in(file, std::ios::binary);
    std::string line;
    for (std::size_t number = 1; std::getline(in, line); ++number) {
        if (line.ends_with('\r')) line.pop_back();
        if (line.empty()) continue;
        const std::optional<wire::Callsign> name = stationNamed(line, error);
        if (!name) {
            error.insert(0, pathText(file) + ", line " + std::to_string(number) + ": ");
            return std::nullopt;
        }
        names.push_back(*name);
    }
    // A folder opens on some systems and reads as an empty file.
    if (in.eof() && std::filesystem::is_regular_file(file, unknown)) return names;
    error = "cannot read " + pathText(file);
    return std::nullopt;
}

bool saveNames(std::span<const wire::Callsign> names, const std::filesystem::path& file,
               std::string& error) {
    std::vector<std::uint8_t> text;
    for (const wire::Callsign& name : names) {
        const std::string line = callsignText(name) + "\n";
        text.insert(text.end(), line.begin(), line.end());
    }
    return saveWhole(file, text, Existing::Replace, error) == Saved::Yes;
}

}  // namespace ultra::app
