#pragma once

// The Monitor window (ultra_gui Monitor mode): what MonitorRunner reports, for the operator.
//  - a scrolling log, one row per event: UTC time (HH:MM:SSZ), from -> to (callsign, else the
//    station's hash; a name learned later replaces the hash in earlier rows), what it was (frame
//    type, PING, session start / end, a message, a data block, a file), the waveform + modulation +
//    code rate, SNR, CFO and the details (a frame's summary, the message's text, a file's name and
//    state - one row per transfer, updated in place until its final state);
//  - the sessions followed: the two stations, start (UTC), duration, the waveform and rate last
//    heard, frames copied and frames missed (MonitorCopyTally: DATA sequence numbers proven sent
//    and not decoded), on the air or ended and why - whether "no message" means "nothing sent" or
//    "not copied";
//  - the stations heard: callsign, last heard (UTC), best SNR, frames, last waveform and rate;
//  - channel activity: a signal on the air now and whether anything in it decoded yet (the monitor's
//    own carrier sense against its last decode: "busy, not decoded" is a signal it cannot read);
//  - Clear, Follow tail, Show frames (off: sessions, messages, data and files only), Save log (the
//    log as shown, UTC lines with the date, to the receive directory; written on a thread of its
//    own, MonitorLogFile);
//  - the files intercepted (2026-12-07, INV-MONITOR-INTERCEPT-001): UTC, from -> to, name, size,
//    progress, state - receiving (bytes heard, holes), complete + CRC OK (the file; its CRC32 the
//    sender's - integrity, not authentication: the tooltip says so), complete + CRC FAIL, incomplete
//    (how much was missing) - an executable or script type flagged - with Save (to <receive
//    directory>/monitor/, under interceptedFileName: never the name off the air; quarantined,
//    INV-OFFAIR-001) and, for text, View (the first kTextProbeBytes, read-only, escaped, long lines
//    cut). Nothing is ever opened. "Auto-save intercepted files" (off by default; AppSettings) saves
//    each file whose CRC matches as it completes, protocol::kOffAirAutoSaveBytesPerHour at most.
//    Saves run on MonitorFileSaver's thread: the render loop never waits on a disk.
// Render thread only. Bounded: the newest kMaxRows rows, kMaxSessions sessions, kMaxStations
// stations and kMaxFiles files are kept; verified files' bytes, kMaxKeptFileBytes between them -
// past it the oldest completed file's bytes are released (its row stays, without Save and View).

#include "gui/modem/monitor_files.hpp"
#include "gui/modem/monitor_station.hpp"
#include "gui/widgets/monitor_log_file.hpp"
#include "protocol/off_air_file.hpp"

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <utility>

namespace ultra {
namespace gui {

class MonitorWindow {
public:
    // Display bounds (memory, not channel quantities): an hour of a busy frequency's frames.
    static constexpr size_t kMaxRows = 5000;
    static constexpr size_t kMaxSessions = 64;
    static constexpr size_t kMaxStations = 256;
    static constexpr size_t kMaxFiles = 256;
    // Verified files' bytes kept for Save and View, all together (a memory bound): past it the
    // oldest completed file's bytes are released.
    static constexpr size_t kMaxKeptFileBytes = size_t{64} << 20;

    // What the monitor's thread reports about itself (MonitorRunner accessors), once a frame.
    struct Activity {
        bool running = false;
        bool channel_busy = false;
        int64_t busy_since_ms = -1;   // audio time the current busy span began (-1: idle)
        int64_t last_decode_ms = -1;  // audio time of the last frame or PING decoded (-1: none)
        int64_t audio_ms = 0;         // audio the monitor has heard
        size_t sessions = 0;          // sessions it follows now
        uint64_t dropped_events = 0;  // events the window did not take in time
        double dropped_audio_s = 0.0; // audio the monitor could not keep up with
    };

    // One event, as it arrives (MonitorRunner stamped its UTC and its session's copy).
    void addEvent(const MonitorEvent& event);
    void clear();
    // Where Save log writes (the receive directory); intercepted files go to its monitor/ folder.
    void setSaveDirectory(const std::string& dir) { save_dir_ = dir; }
    std::string interceptDirectory() const;
    // "Auto-save intercepted files" (AppSettings); the callback tells the app the operator changed it.
    void setAutoSave(bool on) { auto_save_ = on; }
    void setAutoSaveChangedCallback(std::function<void(bool)> cb) { on_auto_save_changed_ = std::move(cb); }
    // Developer (--monitor-auto-view, screenshots): View opens on the first verified text file.
    void setAutoView(bool on) { auto_view_ = on; }
    // The window; *open false closes it.
    void render(bool* open, const Activity& activity);

    size_t rowCount() const { return rows_.size(); }
    size_t fileCount() const { return files_.size(); }
    size_t keptFileBytes() const { return kept_bytes_; }

private:
    enum class RowKind : uint8_t { Frame, Ping, Session, Message, Data, File };
    struct Row {
        uint64_t id = 0;
        RowKind kind = RowKind::Frame;
        int64_t utc_ms = 0;
        std::string time;
        std::string from;
        std::string to;
        std::string what;
        std::string mode;
        std::string snr;
        std::string cfo;
        std::string details;
        std::string file_key;  // File: the transfer (stations, id, name), the row its progress updates
        bool file_open = false;  // File: no final state yet (a later transfer of the key gets a row)
    };
    struct FileEntry {
        uint64_t id = 0;
        std::string key;             // the stations' hashes, the transfer id and the name
        uint32_t from_hash = 0;
        uint32_t to_hash = 0;
        std::string from;            // as named when it was heard
        std::string to;
        std::string name;            // FILE_START's, off the air: shown printable, never a path
        int64_t first_utc_ms = 0;
        int64_t last_utc_ms = 0;
        uint32_t size = 0;
        uint32_t received = 0;
        uint32_t wire_size = 0;
        uint32_t holes = 0;
        bool compressed = false;
        MonitorEvent::FileState state = MonitorEvent::FileState::Receiving;
        std::string error;
        std::shared_ptr<const Bytes> data;  // Verified, until released for memory
        bool released = false;
        bool text = false;
        bool saving = false;
        std::string saved_path;
        std::string save_error;
    };
    struct SessionRow {
        uint32_t initiator = 0;
        uint32_t responder = 0;
        std::string initiator_name;  // as the events named them (a hash until a CONNECT named it)
        std::string responder_name;
        int64_t start_t_ms = 0;      // audio time
        int64_t start_utc_ms = 0;
        std::string mode;            // waveform + modulation + rate of its last frame
        bool has_copy = false;
        uint32_t frames = 0;
        uint32_t missed = 0;
        int64_t session_ms = 0;      // at its last stamped event
        bool ended = false;
        std::string reason;
    };
    struct Station {
        std::string last_heard;
        int64_t last_heard_utc_ms = 0;
        float best_snr_db = 0.0f;
        bool has_snr = false;
        std::string last_mode;
        uint64_t frames = 0;
    };

    void push(Row row);
    // A station as shown: its callsign (from the event, else learned from an earlier one), else
    // 0x and its hash.
    std::string nameOf(const std::string& name, uint32_t hash) const;
    // A CONNECT / CONNECT_ACK named a station: rows that showed its hash show the name.
    void learnName(const std::string& name, uint32_t hash);
    // A station counted under `from_key` is `to_key` (frames, best SNR, last heard merged).
    void mergeStation(const std::string& from_key, const std::string& to_key);
    // Joined mid-QSO (MonitorEvent::Kind::Identified): a placeholder address is a station.
    void identifyAlias(uint32_t alias_hash, const std::string& alias, uint32_t hash,
                       const std::string& name);
    void noteStation(const MonitorEvent& event, const std::string& name, int64_t utc_ms,
                     const std::string& time, const std::string& mode);
    // The newest session of the pair (either order) still on the air, else the newest that ended.
    SessionRow* findSession(uint32_t a, uint32_t b);
    void noteSessionCopy(SessionRow& s, const MonitorEvent& event);
    // The log as shown (Show frames), one UTC line per row, for Save log.
    std::string logText(int64_t saved_utc_ms) const;
    void startSave();
    void renderLog(float height);
    void renderSessions(const Activity& activity, float height);
    void renderStations();
    void addFile(const MonitorEvent& event, const std::string& from, const std::string& to,
                 int64_t utc_ms);
    void releaseFile(FileEntry& f);
    void boundKeptBytes();
    void startFileSave(FileEntry& f);
    void pollFileSaves();
    void openView(const FileEntry& f);
    void renderFiles(const Activity& activity, float height);
    void renderView();

    std::deque<Row> rows_;
    uint64_t next_row_id_ = 1;
    std::deque<SessionRow> sessions_;
    std::map<std::string, Station> stations_;
    std::map<uint32_t, std::string> names_;  // hash -> callsign (bounded like stations_)
    bool follow_tail_ = true;
    bool show_frames_ = true;
    bool scroll_pending_ = false;
    std::string save_dir_;
    std::string save_status_;
    bool save_failed_ = false;
    MonitorLogFile log_file_;
    // Intercepted files.
    std::deque<FileEntry> files_;
    uint64_t next_file_id_ = 1;
    size_t kept_bytes_ = 0;
    bool auto_save_ = false;
    protocol::OffAirSaveBudget auto_save_budget_;  // auto-saves only (the Save button is the operator's)
    bool auto_view_ = false;
    bool auto_view_done_ = false;
    std::function<void(bool)> on_auto_save_changed_;
    bool view_open_ = false;
    std::string view_title_;
    std::string view_text_;
    size_t view_shown_bytes_ = 0;
    size_t view_total_bytes_ = 0;
    // Where View opens: over the Monitor window's log (screen coordinates, from the last frame
    // drawn), never over the Files table whose row was clicked. Placed once per opening.
    bool view_place_ = false;
    float view_area_x_ = 0.0f, view_area_y_ = 0.0f, view_area_w_ = 0.0f, view_area_h_ = 0.0f;
    MonitorFileSaver file_saver_;  // last: its thread is joined first, while the rest still exists
};

}  // namespace gui
}  // namespace ultra
