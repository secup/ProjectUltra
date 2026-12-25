#pragma once

// The messages and files a station sent and received, oldest first, and what became of each.

#include <chrono>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <optional>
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
    std::string peer;  // its callsign
    link::ItemMetadata content;
    std::vector<std::uint8_t> bytes;
    std::size_t stream_bytes = 0;  // Sent's: what it takes of a call's stream, as it is encoded
    Progress progress = Progress::Queued;
    std::string why;                             // Failed's, in plain words
    std::chrono::system_clock::time_point at{};  // when it was queued, or received
};

// Delivered, failed or received.
bool isFinished(const LogEntry& entry);

// A callsign as it is written: "K1ABC-10".
std::string callsignText(const wire::Callsign& callsign);
// The callsign an operator wrote; none, and `error` in plain words, when it is no such thing.
std::optional<wire::Callsign> stationNamed(const std::string& text, std::string& error);

class ContactLog {
   public:
    // Its id. The log sets it, and the time.
    std::uint64_t add(LogEntry entry);
    // The entry of `id`; none when it was removed.
    const LogEntry* find(std::uint64_t id) const;
    // One that is still here.
    const LogEntry& entry(std::uint64_t id) const;
    void progress(std::uint64_t id, Progress now, const std::string& why = {});
    void remove(std::uint64_t id);

    const std::deque<LogEntry>& entries() const { return entries_; }
    // The ids of the entries still to be sent: `to`'s, or with none every station's.
    std::vector<std::uint64_t> queued(const std::string& to = {}) const;
    // The ids of those nothing more happens to: delivered, failed or received.
    std::vector<std::uint64_t> finished() const;

   private:
    std::deque<LogEntry> entries_;  // by id, ascending
    std::uint64_t next_id_ = 0;
};

}  // namespace ultra::app
