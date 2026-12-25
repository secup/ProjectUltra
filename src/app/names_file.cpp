#include "app/names_file.hpp"

#include <cstddef>
#include <cstdint>
#include <fstream>
#include <optional>
#include <system_error>
#include <utility>

#include "app/contact_log.hpp"
#include "app/files.hpp"
#include "monitor/names.hpp"

namespace ultra::app {

NamesFile::NamesFile(std::filesystem::path file) : file_(std::move(file)) {
    std::error_code unknown;
    if (!std::filesystem::exists(file_, unknown) && !unknown) return;
    read();
    if (problem_.empty() && names_.size() > monitor::Names::kMaxNames)
        problem_ = pathText(file_) + ": " + std::to_string(names_.size()) +
                   " callsigns, only the last " + std::to_string(monitor::Names::kMaxNames) +
                   " are used";
    unread_ = !problem_.empty();
}

void NamesFile::read() {
    std::ifstream in(file_, std::ios::binary);
    std::string line;
    std::size_t bad = 0;
    std::size_t first_bad = 0;
    for (std::size_t number = 1; std::getline(in, line); ++number) {
        if (line.ends_with('\r')) line.pop_back();
        if (line.empty()) continue;
        if (const std::optional<wire::Callsign> name = wire::makeCallsign(line)) {
            names_.push_back(*name);
        } else if (++bad == 1) {
            first_bad = number;
        }
    }
    // A folder opens on some systems and reads as an empty file.
    std::error_code unknown;
    if (!in.eof() || !std::filesystem::is_regular_file(file_, unknown))
        problem_ = "cannot read " + pathText(file_);
    else if (bad == 1)
        problem_ = pathText(file_) + ", line " + std::to_string(first_bad) + ": invalid callsign";
    else if (bad > 1)
        problem_ = pathText(file_) + ": " + std::to_string(bad) +
                   " invalid callsigns, first on line " + std::to_string(first_bad);
}

bool NamesFile::save(std::span<const wire::Callsign> names, std::string& error) {
    if (unread_) {
        const std::optional<std::filesystem::path> aside = keepAside(file_, error);
        if (!aside) return false;
        problem_ += ". Backup: " + pathText(*aside);
        unread_ = false;
    }
    std::vector<std::uint8_t> text;
    for (const wire::Callsign& name : names) {
        const std::string line = callsignText(name) + "\n";
        text.insert(text.end(), line.begin(), line.end());
    }
    return saveWhole(file_, text, Existing::Replace, error) == Saved::Yes;
}

}  // namespace ultra::app
