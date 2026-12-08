#pragma once

// Intercepted files on disk (monitor mode, 2026-12-07; docs/MONITOR_MODE_DESIGN_2026_12_07.md, step 6).
//
// A file the monitor rebuilt from the air (MonitorTraffic: every byte heard, inflated when sent
// compressed, its CRC32 the one FILE_START carried - integrity against the channel, never proof of
// who sent it) can be saved by the GUI's Monitor window, by the TNC (`MONITOR SAVE <dir>`) and by
// `ultra prx --monitor --save-files DIR`. Everything that touches the disk is the station's own
// receive code, protocol/off_air_file.hpp (INV-OFFAIR-001): the sender's name through
// sanitizeOffAirFileName, an exclusive create (never an overwrite), mode 0644, the platform's
// quarantine mark. This file adds what is the monitor's:
//  - interceptedFileName: <UTC stamp>_<FROM>-<TO>_<sanitized name> (the stations made safe the same
//    way; an unnamed station is 0x and its hash);
//  - MonitorFileSaver: the write on a thread of its own, so a front end's loop (ultra_gui's render
//    loop feeds the receiver; ultra_tnc's tick does) never waits on a disk;
//  - looksLikeText / textPreview: the View window's text - shown only when the file is text (its
//    first kTextProbeBytes valid UTF-8, no control character but tab, LF, CR, FF), and then through
//    the display escape (ultra/display_safe.hpp: bidi and format characters shown as \uXXXX), its
//    lines cut at kTextPreviewLineBytes.

#include "ultra/types.hpp"

#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace ultra {
namespace gui {

// The most of a file the text test reads and the View window shows.
constexpr size_t kTextProbeBytes = 64 * 1024;
// A View line longer than this is cut (a "text" file of one 64 KiB line is not read as text).
constexpr size_t kTextPreviewLineBytes = 1024;

// A station as it goes into a file name: its callsign made safe, or 0x and the hash MonitorStation
// writes as #XXXXXX.
std::string interceptedStationToken(const std::string& station);
// "<UTC stamp>_<FROM>-<TO>_<sanitized name>", e.g. 20261207_193351Z_ALPHA-BRAVO_notes.txt.
std::string interceptedFileName(int64_t utc_ms, const std::string& from, const std::string& to,
                                const std::string& raw_name);

// Valid UTF-8 (no overlong forms, no surrogates, nothing past U+10FFFF) and no control character but
// \t \n \r \f, over the first kTextProbeBytes (a character cut at that bound is not an error). An
// empty file is not text.
bool looksLikeText(const Bytes& bytes);
// The first `max_bytes` for display: cut at a character boundary, then displaySafeText (CR LF and
// lone CR made LF, a tab four spaces, every other control and every bidi / format character
// escaped), each line cut at kTextPreviewLineBytes.
std::string textPreview(const Bytes& bytes, size_t max_bytes = kTextProbeBytes);

struct InterceptedSave {
    bool ok = false;
    std::string path;   // the file written (ok), or the one that could not be
    std::string error;  // why not (ok false)
    bool quarantined = false;  // the platform's untrusted-download mark is on it
    uint64_t tag = 0;   // the caller's (MonitorFileSaver)
};

// protocol::writeOffAirFile, synchronous, on the caller's thread (prx; the saver's thread).
InterceptedSave writeInterceptedFile(const std::string& dir, const std::string& name,
                                     const Bytes& bytes);

class MonitorFileSaver {
public:
    MonitorFileSaver() = default;
    MonitorFileSaver(const MonitorFileSaver&) = delete;
    MonitorFileSaver& operator=(const MonitorFileSaver&) = delete;
    // Writes still queued are finished (the app is closing: a few files' writes).
    ~MonitorFileSaver();

    // Queue one file; returns at once (a lock held only to append to the queue, never across a write).
    void save(std::string dir, std::string name, std::shared_ptr<const Bytes> bytes, uint64_t tag);
    // The saves finished since the last call; never waits on a write.
    std::vector<InterceptedSave> poll();
    // Queued or being written.
    size_t pending() const;

private:
    struct Job {
        std::string dir;
        std::string name;
        std::shared_ptr<const Bytes> bytes;
        uint64_t tag = 0;
    };
    void run();

    mutable std::mutex mutex_;
    std::condition_variable wake_;
    std::deque<Job> jobs_;
    std::vector<InterceptedSave> done_;
    size_t writing_ = 0;
    bool stop_ = false;
    std::thread thread_;  // started with the first save
};

}  // namespace gui
}  // namespace ultra
