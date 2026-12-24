#include "app/contact_log.hpp"

#include <algorithm>
#include <utility>

namespace ultra::app {

std::string callsignText(const wire::Callsign& callsign) {
    const auto end = std::ranges::find(callsign.chars, '\0');
    std::string text(callsign.chars.begin(), end);
    if (callsign.ssid != 0) text += "-" + std::to_string(callsign.ssid);
    return text;
}

std::uint64_t ContactLog::add(LogEntry entry) {
    entry.id = entries_.size();
    entry.at = std::chrono::system_clock::now();
    entries_.push_back(std::move(entry));
    return entries_.back().id;
}

void ContactLog::progress(std::uint64_t id, Progress now, const std::string& why) {
    LogEntry& entry = entries_.at(id);
    entry.progress = now;
    entry.why = why;
}

}  // namespace ultra::app
