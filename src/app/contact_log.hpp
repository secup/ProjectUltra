#pragma once

// The messages and files a station sent and received, oldest first, and what became of each.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <vector>

#include "link/item_metadata.hpp"
#include "wire/station.hpp"

namespace ultra::app {

enum class Direction : std::uint8_t { Sent, Received };

// Received content is Delivered: it is logged once it is here whole.
enum class Progress : std::uint8_t { Queued, Sending, Delivered, Failed };

struct LogEntry {
    std::uint64_t id = 0;  // never reused; the log's order
    Direction direction = Direction::Sent;
    std::string peer;  // its callsign; empty for a caller the engine gave no name for
    link::ItemMetadata content;
    std::vector<std::uint8_t> bytes;
    Progress progress = Progress::Queued;
    std::string why;                             // Failed's, in plain words
    std::chrono::system_clock::time_point at{};  // when it was queued, or received
};

// A callsign as it is written: "K1ABC-10".
std::string callsignText(const wire::Callsign& callsign);

class ContactLog {
   public:
    // Its id. The log sets it, and the time.
    std::uint64_t add(LogEntry entry);
    // The entry of `id`; the ids are add's.
    const LogEntry& entry(std::uint64_t id) const { return entries_.at(id); }
    void progress(std::uint64_t id, Progress now, const std::string& why = {});

    const std::deque<LogEntry>& entries() const { return entries_; }

   private:
    std::deque<LogEntry> entries_;  // entry `id` at index id: none is ever removed
};

}  // namespace ultra::app
