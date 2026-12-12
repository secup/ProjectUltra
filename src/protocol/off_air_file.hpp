#pragma once
// off_air_file.hpp - a file received off the air, kept safe (INV-OFFAIR-001, 2026-12-07).
//
// One implementation for every place a file from the air reaches the disk: the station's receive
// (FileTransferController - the GUI and the TNC both run it), the TNC's move into its receive
// directory, and the monitor's interception (GUI, TNC MONITOR SAVE, ultra prx --save-files).
//
// Threat model: anyone on the frequency can transmit crafted frames and forge a callsign; the
// connected peer chooses its file's name, size and bytes; the monitor takes frames from every
// station it hears. The CRC32 in FILE_START proves the bytes survived the channel, never who sent
// them (anyone computes it). So:
//   - the name off the air never reaches the file system as it is (sanitizeOffAirFileName);
//   - a file is created exclusively (never overwriting, no check-then-open race), mode 0644 (never
//     executable), and marked as downloaded from an untrusted source the way browsers mark
//     downloads: com.apple.quarantine on macOS (Gatekeeper asks before anything in it runs), a
//     Zone.Identifier stream with ZoneId=3 on Windows (Mark-of-the-Web) - writeOffAirFile;
//   - nothing in this program opens a received file: the operator does, warned of executable and
//     script types (isExecutableFileType);
//   - sizes are bounded by the protocol's own limit, kFileTransferMaxBytes (wire/file_payload.hpp: the
//     24-bit size / offset field, 16 MiB - 1, the most a sender sends: ~7 h of air at 5 kbps): a
//     file inflates to its declared size at most, bytes past it are dropped, and a receive holds
//     about twice its size at most (assembled + ahead of a gap).

#include "ultra/types.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <string>
#include <string_view>
#include <utility>

namespace ultra {
namespace protocol {

// The longest name kept, in bytes (ASCII after sanitizing): far past any real name, well inside
// every file system's 255-byte component limit once a monitor's stamp prefix is added.
constexpr size_t kMaxOffAirFileNameBytes = 100;

// The name to save a file under, from the name its sender gave it (untrusted): its basename
// (after the last '/' or '\'); every character outside [A-Za-z0-9._ -] - controls, NUL, tabs,
// separators, ':', the characters Windows forbids (<>"|?*), every non-ASCII character (one '_' per
// character: bidi overrides, zero-width and look-alike characters included) - becomes '_'; dot
// runs and space runs collapse ("..": never a parent; a run of spaces cannot push a real extension
// out of sight); no leading dot (hidden file), dash (read as an option) or space, no trailing dot
// or space (Windows drops them); a Windows device name (CON, PRN, AUX, NUL, COM0-9, LPT0-9, with
// any extension, "CON .txt" too) gets a '_' prefix; at most kMaxOffAirFileNameBytes, an extension of up to 16
// bytes kept; empty -> "file". An ASCII allowlist, not a denylist: what it lets through is known.
std::string sanitizeOffAirFileName(std::string_view raw);

// An executable, script or active-content type by its (last) extension, case-insensitive -
// what a double-click runs or a browser executes: .exe .scr .bat .cmd .com .ps1 .vbs .js .jar
// .app .pkg .dmg .sh .command .py .msi .lnk .html .svg and the like. "" when it is not.
std::string executableFileType(std::string_view name);
inline bool isExecutableFileType(std::string_view name) { return !executableFileType(name).empty(); }

struct OffAirFileWrite {
    bool ok = false;
    std::string path;         // the file written (or the last path tried)
    std::string error;        // why not, when !ok
    bool quarantined = false; // the platform's untrusted-download mark is on it (macOS, Windows)
};

// Writes `bytes` to a NEW file `name` in `dir` (created if missing; "" = the current directory):
// exclusive create (O_CREAT | O_EXCL; Windows _O_EXCL), "_1".."_1000" before the extension while
// the name is taken - never an overwrite; mode 0644; the quarantine mark set (best effort: a file
// system without extended attributes / streams keeps the file, quarantined = false); a write that
// fails removes the file it created. `name` must already be a safe basename (sanitizeOffAirFileName
// or a name built from one): one with a separator, a leading dot, a NUL or nothing in it is refused.
OffAirFileWrite writeOffAirFile(const std::string& dir, const std::string& name, const uint8_t* data,
                                size_t size);
inline OffAirFileWrite writeOffAirFile(const std::string& dir, const std::string& name,
                                       const Bytes& bytes) {
    return writeOffAirFile(dir, name, bytes.data(), bytes.size());
}

// The platform's untrusted-download mark is on `path` (macOS com.apple.quarantine, Windows
// Zone.Identifier); false where the platform has none (Linux: the mode bits are the guard).
bool hasQuarantineMark(const std::string& path);

// Files saved without the operator asking for each one (the monitor's auto-save, TNC MONITOR SAVE)
// keep to kOffAirAutoSaveBytesPerHour over any hour. HF cannot come near it - the fastest rung
// carries ~7 kbps raw, ~3.2 MB an hour - so it stops nothing a radio can deliver, only a runaway
// (a recording replayed faster than real time, a fault feeding the same audio in a loop).
constexpr uint64_t kOffAirAutoSaveBytesPerHour = uint64_t{64} << 20;

class OffAirSaveBudget {
public:
    explicit OffAirSaveBudget(uint64_t bytes_per_hour = kOffAirAutoSaveBytesPerHour)
        : cap_(bytes_per_hour) {}
    // Takes `bytes` from the last hour's budget at `now_ms` (any monotonic clock, ms): false, and
    // nothing taken, when it would go past it.
    bool take(uint64_t bytes, int64_t now_ms);
    uint64_t usedInLastHour(int64_t now_ms);
    uint64_t cap() const { return cap_; }

private:
    void expire(int64_t now_ms);
    uint64_t cap_;
    uint64_t used_ = 0;
    std::deque<std::pair<int64_t, uint64_t>> spent_;  // (time, bytes), oldest first
};

}  // namespace protocol
}  // namespace ultra
