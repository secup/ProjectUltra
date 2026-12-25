#include "app/contact_log.hpp"

#include <algorithm>
#include <cassert>
#include <stdexcept>
#include <utility>

namespace ultra::app {

std::string callsignText(const wire::Callsign& callsign) {
    const auto end = std::ranges::find(callsign.chars, '\0');
    std::string text(callsign.chars.begin(), end);
    if (callsign.ssid != 0) text += "-" + std::to_string(callsign.ssid);
    return text;
}

bool isFinished(const LogEntry& entry) {
    return entry.progress == Progress::Delivered || entry.progress == Progress::Failed;
}

std::optional<wire::Callsign> stationNamed(const std::string& text, std::string& error) {
    const std::optional<wire::Callsign> callsign = wire::makeCallsign(text);
    if (!callsign) error = "\"" + text + "\" is not a valid callsign";
    return callsign;
}

std::uint64_t ContactLog::add(LogEntry entry) {
    entry.id = next_id_++;
    entry.at = std::chrono::system_clock::now();
    entries_.push_back(std::move(entry));
    return entries_.back().id;
}

const LogEntry* ContactLog::find(std::uint64_t id) const {
    const auto at = std::ranges::lower_bound(entries_, id, {}, &LogEntry::id);
    return at == entries_.end() || at->id != id ? nullptr : &*at;
}

const LogEntry& ContactLog::entry(std::uint64_t id) const {
    const LogEntry* const found = find(id);
    if (found == nullptr) throw std::out_of_range("no such log entry");
    return *found;
}

void ContactLog::progress(std::uint64_t id, Progress now, const std::string& why) {
    const auto entry = std::ranges::lower_bound(entries_, id, {}, &LogEntry::id);
    assert(entry != entries_.end() && entry->id == id);
    entry->progress = now;
    entry->why = why;
}

void ContactLog::remove(std::uint64_t id) {
    std::erase_if(entries_, [id](const LogEntry& entry) { return entry.id == id; });
}

std::vector<std::uint64_t> ContactLog::queued(const std::string& to) const {
    std::vector<std::uint64_t> ids;
    for (const LogEntry& entry : entries_)
        if (entry.progress == Progress::Queued && (to.empty() || entry.peer == to))
            ids.push_back(entry.id);
    return ids;
}

std::vector<std::uint64_t> ContactLog::finished() const {
    std::vector<std::uint64_t> ids;
    for (const LogEntry& entry : entries_)
        if (isFinished(entry)) ids.push_back(entry.id);
    return ids;
}

}  // namespace ultra::app
