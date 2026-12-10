#pragma once

// Callbook: the callsigns this station has heard name themselves, remembered across runs
// (2026-12-08, INV-CALLBOOK-001; docs/MONITOR_MODE_DESIGN_2026_12_07.md, "Remembered callsigns").
//
// A compact OFDM DATA frame and every control frame carry only 24-bit callsign hashes
// (v2::hashCallsign); a name is on the air only in a CONNECT / CONNECT_ACK. A monitor that tuned in
// after the handshake shows a station it has heard before as its hash. The callbook names it:
//  - Learned only from a handshake frame whose callsign hashes to the address it came from
//    (hashCallsign(call) == src_hash), in the callsign alphabet (A-Z 0-9 / -, 3..9 characters: what a
//    ConnectFrame carries, INV-OFFAIR-001): the monitor's heard CONNECT / CONNECT_ACK, and this
//    station's own sessions (its own callsign, and the peer's as the peer's handshake frame named it;
//    StationCore, both front ends).
//  - A hash two remembered callsigns share names nobody: nameFor() is "" for it.
//  - What it names is shown as REMEMBERED, never as a name heard this session (the monitor writes
//    "~CALL", MonitorStation::nameOf; the GUI dims it with a tooltip, the TNC writes 0xHASH~CALL).
// The file: plain text, one line per callsign, "CALLSIGN YYYY-MM-DDTHH:MM:SSZ" (last heard, UTC),
// newest first, '#' lines comments. Read back strictly: a line in any other form, a callsign outside
// the alphabet or its length bound, a time that is not a date is skipped; the hash is recomputed,
// never read; at most kMaxFileBytes are read and kMaxEntries kept (the least recently heard go
// first). Written whole to a temporary file then renamed over the old one (a crash leaves the old
// file or the new one, never half of one), merged first with what the file holds now (another
// station process on the machine - the GUI and the TNC - keeps what it learned). Local only: nothing
// sends it anywhere; diagnostics bundles (ultra_report) carry a fixed list of files, not this one.
// Thread-safe (one leaf mutex, never held across a file operation or a call out): the monitor's
// thread and the protocol's callbacks learn and look up; a front end's loop saves through
// CallbookWriter, on a thread of its own (ultra_gui's render loop feeds the receiver, ultra_tnc's tick
// does: neither may wait on a disk).

#include "protocol/frame_v2.hpp"
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <map>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <string_view>
#include <thread>
#include <utility>
#include <vector>

namespace ultra {
namespace gui {

class Callbook {
public:
    // A memory and file bound (not a channel quantity): years of a busy band's stations.
    static constexpr size_t kMaxEntries = 4096;
    // What a ConnectFrame's callsign carries (protocol::kMaxCallsignTextChars: an 11-character base
    // and -SSID) and the shortest callsign there is (parseCallsign).
    static constexpr size_t kMinCallsignChars = protocol::kMinCallsignBaseChars;
    static constexpr size_t kMaxCallsignChars = protocol::kMaxCallsignTextChars;
    // A line is a callsign, one space and a 20-character time: anything longer is not one.
    static constexpr size_t kMaxLineBytes = 64;
    // At most this much of a file is read: kMaxEntries lines and their header, with room to spare.
    static constexpr size_t kMaxFileBytes = 512 * 1024;

    struct LoadStats {
        size_t accepted = 0;   // entries read (before the kMaxEntries bound)
        size_t rejected = 0;   // lines that were not an entry (comments and blank lines are not counted)
        bool truncated = false;  // the file was longer than kMaxFileBytes: the rest was not read
        bool ok = true;        // false: the file exists and could not be read
    };

    // The callsign as the callbook keeps it - upper case, every character A-Z 0-9 / -, 3..9 of
    // them - or "" when `call` is not one.
    static std::string normalize(std::string_view call);

    // `call` named itself from the 24-bit address `hash` at `utc_ms`: remembered when it is a
    // callsign (normalize) and hashCallsign(call) == hash. True when remembered (new or refreshed).
    bool learn(std::string_view call, uint32_t hash, int64_t utc_ms);
    // The one callsign remembered for `hash`; "" when none, or when two share it (ambiguous).
    std::string nameFor(uint32_t hash) const;
    size_t size() const;
    // Learned something since the last load or save.
    bool dirty() const;

    // The file's text (a header comment, then one line per entry, the most recently heard first).
    std::string text() const;
    // Merge entries from a file's text (the later last-heard of a callsign wins); returns what it read.
    LoadStats mergeText(std::string_view text);
    // Read `path` (a missing file is an empty callbook, ok); merged into what is held.
    LoadStats load(const std::string& path);
    // Merge with what `path` holds now, then write it whole (temporary file + rename). Clears dirty
    // on success; never throws.
    bool save(const std::string& path, std::string* error = nullptr);

    // "CALL YYYY-MM-DDTHH:MM:SSZ" parts (CTest).
    static std::string formatUtc(int64_t utc_ms);
    static bool parseUtc(std::string_view s, int64_t& utc_ms);

    // Where a front end keeps it: beside ultra_gui's settings.ini (`settings_path`'s directory), or
    // in ultra_tnc's config directory ($XDG_CONFIG_HOME/ultra_tnc, ~/.config/ultra_tnc,
    // %APPDATA%\ultra_tnc).
    static std::string pathBeside(const std::string& settings_path);
    static std::string defaultTncPath();

private:
    struct Entry {
        int64_t last_utc_ms = 0;
        uint32_t hash = 0;
    };
    // Insert or refresh (the later time wins); evicts past kMaxEntries. Lock held.
    bool putLocked(const std::string& call, int64_t utc_ms);
    void eraseLocked(const std::string& call);

    mutable std::mutex mutex_;
    std::map<std::string, Entry> entries_;                    // callsign -> last heard, its hash
    std::set<std::pair<int64_t, std::string>> by_age_;        // (last heard, callsign): eviction order
    std::map<uint32_t, std::vector<std::string>> by_hash_;    // hash -> callsigns (ambiguity)
    bool dirty_ = false;
};

// Saves a Callbook off the caller's thread: saveIfDirty() never waits on a disk (one write at a
// time, on a thread of its own); flush() is the last write, on the caller's (the app is closing).
class CallbookWriter {
public:
    CallbookWriter() = default;
    CallbookWriter(const CallbookWriter&) = delete;
    CallbookWriter& operator=(const CallbookWriter&) = delete;
    ~CallbookWriter();

    // The callbook and its file ("" or "none": never written).
    void attach(std::shared_ptr<Callbook> book, std::string path);
    // A write of a callbook that learned something, unless one is in progress. Never blocks.
    void saveIfDirty();
    // Waits for a write in progress, then writes once more if it learned something since.
    void flush();
    bool busy() const { return busy_.load(std::memory_order_acquire); }
    const std::string& path() const { return path_; }

private:
    std::shared_ptr<Callbook> book_;
    std::string path_;
    std::thread thread_;
    std::atomic<bool> busy_{false};
};

}  // namespace gui
}  // namespace ultra
