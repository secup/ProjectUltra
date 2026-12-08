// monitor_window.cpp - the Monitor window (monitor_window.hpp).

#include "monitor_window.hpp"

#include "gui/modem/monitor_utc.hpp"
#include "imgui.h"
#include "protocol/frame_v2.hpp"
#include "protocol/off_air_file.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/types.hpp"

#include <algorithm>
#include <cctype>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <initializer_list>
#include <vector>

namespace ultra {
namespace gui {

namespace {

// A session's length: M:SS, or H:MM:SS past an hour.
std::string duration(int64_t ms) {
    const int64_t s = std::max<int64_t>(0, ms) / 1000;
    char buf[32];
    if (s >= 3600) {
        std::snprintf(buf, sizeof(buf), "%lld:%02lld:%02lld", static_cast<long long>(s / 3600),
                      static_cast<long long>((s / 60) % 60), static_cast<long long>(s % 60));
    } else {
        std::snprintf(buf, sizeof(buf), "%lld:%02lld", static_cast<long long>(s / 60),
                      static_cast<long long>(s % 60));
    }
    return buf;
}

// `s` padded with spaces to `width` (a column of the saved log), then one space.
std::string padded(const std::string& s, size_t width) {
    std::string out = s;
    if (out.size() < width) out.append(width - out.size(), ' ');
    out += ' ';
    return out;
}

std::string oneDecimal(float v, const char* unit) {
    if (!std::isfinite(v)) return "";
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f%s", static_cast<double>(v), unit);
    return buf;
}

bool named(const std::string& name) { return !name.empty() && name[0] != '#'; }

// A name taken from the callbook ("~CALL", INV-CALLBOOK-001), not heard on the air since the monitor
// started: shown dimmed, with what it means on hover - never like a callsign heard.
constexpr const char* kRememberedMeaning =
    "remembered from an earlier session (matched by its 24-bit address hash).\n"
    "It has not named itself on the air since the monitor started: another callsign\n"
    "with the same hash would be shown the same.";

void stationText(const std::string& name) {
    if (!monitorRememberedName(name)) {
        ImGui::TextUnformatted(name.c_str());
        return;
    }
    ImGui::TextDisabled("%s", name.c_str());
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s: %s", name.substr(1).c_str(), kRememberedMeaning);
}

// "A -> B", each station as stationText shows it.
void stationPair(const std::string& a, const std::string& b) {
    stationText(a);
    ImGui::SameLine(0.0f, 0.0f);
    ImGui::TextUnformatted(" -> ");
    ImGui::SameLine(0.0f, 0.0f);
    stationText(b);
}

std::string hexOf(uint32_t hash) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%06X", static_cast<unsigned>(hash & 0xFFFFFFu));
    return buf;
}

// MonitorStation writes an unnamed station as # and its hash.
std::string sharpOf(uint32_t hash) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "#%06X", static_cast<unsigned>(hash & 0xFFFFFFu));
    return buf;
}

void replaceAll(std::string& s, const std::string& from, const std::string& to) {
    if (from.empty()) return;
    for (size_t at = s.find(from); at != std::string::npos; at = s.find(from, at + to.size())) {
        s.replace(at, from.size(), to);
    }
}

// replaceAll for a placeholder name ("?1"): not where it is the start of a longer one ("?12").
void replaceName(std::string& s, const std::string& from, const std::string& to) {
    if (from.empty()) return;
    for (size_t at = s.find(from); at != std::string::npos;) {
        const size_t end = at + from.size();
        if (end < s.size() && std::isdigit(static_cast<unsigned char>(s[end]))) {
            at = s.find(from, end);
            continue;
        }
        s.replace(at, from.size(), to);
        at = s.find(from, at + to.size());
    }
}

// replaceAll for a callsign shown as remembered ("~VK2AB"): not where it is the start of a longer
// one ("~VK2ABC").
void replaceCallsign(std::string& s, const std::string& from, const std::string& to) {
    if (from.empty()) return;
    auto callsignChar = [](unsigned char c) { return std::isalnum(c) || c == '/' || c == '-'; };
    for (size_t at = s.find(from); at != std::string::npos;) {
        const size_t end = at + from.size();
        if (end < s.size() && callsignChar(static_cast<unsigned char>(s[end]))) {
            at = s.find(from, end);
            continue;
        }
        s.replace(at, from.size(), to);
        at = s.find(from, at + to.size());
    }
}

// The widest of `samples` in the current font, plus the cell padding: a fixed column that fits
// what it shows (a table sized to fit its first, empty frame stays at its headers' widths).
float columnWidth(std::initializer_list<const char*> samples) {
    float w = 0.0f;
    for (const char* s : samples) w = std::max(w, ImGui::CalcTextSize(s).x);
    return w + ImGui::GetStyle().CellPadding.x * 2.0f;
}

const char* waveformLabel(protocol::WaveformMode w) {
    switch (w) {
        case protocol::WaveformMode::MC_DPSK: return "MC-DPSK";
        case protocol::WaveformMode::OFDM_NARROW: return "OFDM 500";
        default: return "OFDM";
    }
}

// Text off the air on one line: the shared display escape (INV-OFFAIR-001).
std::string printable(const std::string& text) { return ultra::displaySafe(text); }

// What CRC OK means, wherever it is shown.
constexpr const char* kCrcOkMeaning =
    "CRC OK: the bytes are the ones their sender sent (nothing lost or changed on the air).\n"
    "It is not proof of who sent them: the sender is not authenticated; callsigns can be faked.";

// A byte count as people read it: 512 B, 6.1 KB, 2.3 MB (1024-based, as file managers show).
std::string sizeText(uint64_t n) {
    char buf[32];
    if (n < 1024) {
        std::snprintf(buf, sizeof(buf), "%llu B", static_cast<unsigned long long>(n));
    } else if (n < 1024ull * 1024ull) {
        std::snprintf(buf, sizeof(buf), "%.1f KB", static_cast<double>(n) / 1024.0);
    } else {
        std::snprintf(buf, sizeof(buf), "%.1f MB", static_cast<double>(n) / (1024.0 * 1024.0));
    }
    return buf;
}

std::string holesText(uint32_t holes) {
    return std::to_string(holes) + (holes == 1 ? " hole" : " holes");
}

// A transfer's state in words (the log row, the Files table, its tooltip).
std::string fileStateText(MonitorEvent::FileState state, uint32_t received, uint32_t wire_size,
                          uint32_t holes, bool compressed) {
    using S = MonitorEvent::FileState;
    const std::string of = wire_size > 0 ? " of " + std::to_string(wire_size) : std::string();
    switch (state) {
        case S::Verified: return "complete, CRC OK";
        case S::Failed: return "complete, CRC FAIL";
        case S::Incomplete: {
            if (wire_size > received) {
                return "incomplete: " + std::to_string(wire_size - received) + of +
                       " bytes missing (" + holesText(holes) + ")";
            }
            return "incomplete: " + std::to_string(received) + " bytes heard" +
                   (compressed ? ", its end never heard" : "") + " (" + holesText(holes) + ")";
        }
        case S::Receiving:
        default:
            return "receiving " + std::to_string(received) + of + " bytes" +
                   (compressed ? " (compressed)" : "") +
                   (holes > 0 ? ", " + holesText(holes) : std::string());
    }
}

ImVec4 colorOf(uint8_t kind) {
    switch (kind) {
        case 1: return ImVec4(0.55f, 0.75f, 1.0f, 1.0f);  // Ping
        case 2: return ImVec4(1.0f, 0.85f, 0.35f, 1.0f);  // Session
        case 3: return ImVec4(0.45f, 1.0f, 0.45f, 1.0f);  // Message
        case 4: return ImVec4(0.75f, 0.9f, 0.75f, 1.0f);  // Data
        case 5: return ImVec4(0.6f, 1.0f, 0.9f, 1.0f);    // File
        default: return ImVec4(0.85f, 0.85f, 0.85f, 1.0f);
    }
}

}  // namespace

void MonitorWindow::push(Row row) {
    row.id = next_row_id_++;
    rows_.push_back(std::move(row));
    while (rows_.size() > kMaxRows) rows_.pop_front();
    scroll_pending_ = true;
}

std::string MonitorWindow::nameOf(const std::string& name, uint32_t hash) const {
    auto it = names_.find(hash);
    // A name heard on the air outranks one remembered (an event built before it was heard).
    if (named(name) && !(monitorRememberedName(name) && it != names_.end() &&
                         !monitorRememberedName(it->second))) {
        return name;
    }
    return it != names_.end() ? it->second : hexOf(hash);
}

void MonitorWindow::learnName(const std::string& name, uint32_t hash) {
    if (!named(name) || hash == 0) return;
    auto it = names_.find(hash);
    if (it != names_.end() && it->second == name) return;
    // A remembered name never replaces one heard on the air.
    if (it != names_.end() && monitorRememberedName(name) && !monitorRememberedName(it->second)) return;
    if (it == names_.end() && names_.size() >= kMaxStations) names_.erase(names_.begin());
    const std::string previous = it != names_.end() ? it->second : std::string();
    names_[hash] = name;
    // A station heard before it was named has its frames counted under its hash (or the name the
    // callbook remembered for it): one entry.
    mergeStation(hexOf(hash), name);
    if (!previous.empty()) mergeStation(previous, name);
    // Bounded (kMaxRows) and once per station named: the rows that showed the hash (or the
    // remembered name) show the name.
    const std::string hex = hexOf(hash);
    const std::string sharp = sharpOf(hash);
    for (Row& r : rows_) {
        if (r.from == hex || (!previous.empty() && r.from == previous)) r.from = name;
        if (r.to == hex || (!previous.empty() && r.to == previous)) r.to = name;
        replaceAll(r.details, hex, name);
        replaceAll(r.details, sharp, name);
        if (!previous.empty()) replaceCallsign(r.details, previous, name);
    }
}

void MonitorWindow::mergeStation(const std::string& from_key, const std::string& to_key) {
    auto unnamed = stations_.find(from_key);
    if (unnamed == stations_.end() || from_key == to_key) return;
    Station merged = unnamed->second;
    stations_.erase(unnamed);
    auto [named_it, inserted] = stations_.emplace(to_key, merged);
    if (!inserted) {
        Station& s = named_it->second;
        s.frames += merged.frames;
        if (merged.has_snr && (!s.has_snr || merged.best_snr_db > s.best_snr_db)) {
            s.best_snr_db = merged.best_snr_db;
            s.has_snr = true;
        }
        if (merged.last_heard_utc_ms > s.last_heard_utc_ms) {
            s.last_heard_utc_ms = merged.last_heard_utc_ms;
            s.last_heard = merged.last_heard;
            if (!merged.last_mode.empty()) s.last_mode = merged.last_mode;
        }
    }
}

// What was shown under a placeholder ("?1": a direction the monitor followed by its CRC seed alone)
// is the station's: its rows, its station entry. The placeholder is never reused.
void MonitorWindow::identifyAlias(uint32_t alias_hash, const std::string& alias, uint32_t hash,
                                  const std::string& name) {
    if (alias.empty()) return;
    names_.erase(alias_hash);
    const std::string shown = nameOf(name, hash);
    mergeStation(alias, shown);
    for (Row& r : rows_) {
        if (r.from == alias) r.from = shown;
        if (r.to == alias) r.to = shown;
        // The window's own name for the station (its callsign, else 0x and its hash), as in the
        // From / To columns and the rows that come after: not MonitorStation's "#hash".
        replaceName(r.details, alias, shown);
    }
}

void MonitorWindow::noteStation(const MonitorEvent& ev, const std::string& name, int64_t utc_ms,
                                const std::string& time, const std::string& mode) {
    auto it = stations_.find(name);
    if (it == stations_.end()) {
        if (stations_.size() >= kMaxStations) {
            auto oldest = std::min_element(stations_.begin(), stations_.end(),
                                           [](const auto& a, const auto& b) {
                                               return a.second.last_heard_utc_ms <
                                                      b.second.last_heard_utc_ms;
                                           });
            stations_.erase(oldest);
        }
        it = stations_.emplace(name, Station{}).first;
    }
    Station& s = it->second;
    s.last_heard = time;
    s.last_heard_utc_ms = utc_ms;
    if (std::isfinite(ev.snr_db) && (!s.has_snr || ev.snr_db > s.best_snr_db)) {
        s.best_snr_db = ev.snr_db;
        s.has_snr = true;
    }
    if (!mode.empty()) s.last_mode = mode;
    ++s.frames;
}

MonitorWindow::SessionRow* MonitorWindow::findSession(uint32_t a, uint32_t b) {
    SessionRow* ended = nullptr;
    for (auto it = sessions_.rbegin(); it != sessions_.rend(); ++it) {
        const bool pair = (it->initiator == a && it->responder == b) ||
                          (it->initiator == b && it->responder == a);
        if (!pair) continue;
        if (!it->ended) return &*it;
        if (!ended) ended = &*it;
    }
    return ended;
}

void MonitorWindow::noteSessionCopy(SessionRow& s, const MonitorEvent& ev) {
    if (!ev.has_copy) return;
    s.has_copy = true;
    s.frames = ev.copy_frames;
    s.missed = ev.copy_missed;
    s.session_ms = ev.session_ms;
}

void MonitorWindow::addEvent(const MonitorEvent& ev) {
    const int64_t utc_ms = ev.utc_ms >= 0 ? ev.utc_ms : utcNowMs();
    const std::string time = utcClock(utc_ms);
    learnName(ev.from, ev.from_hash);
    learnName(ev.to, ev.to_hash);
    Row row;
    row.utc_ms = utc_ms;
    row.time = time;
    row.from = nameOf(ev.from, ev.from_hash);
    row.to = nameOf(ev.to, ev.to_hash);
    switch (ev.kind) {
        case MonitorEvent::Kind::Ping:
            row.kind = RowKind::Ping;
            row.from.clear();
            row.to.clear();
            row.what = ev.narrowband ? "PING 500 Hz" : "PING";
            row.snr = oneDecimal(ev.snr_db, " dB");
            row.cfo = oneDecimal(ev.cfo_hz, " Hz");
            row.details = "a station is looking for a peer";
            break;
        case MonitorEvent::Kind::Frame: {
            row.kind = RowKind::Frame;
            row.what = ev.has_frame_type ? protocol::v2::frameTypeToString(ev.frame_type) : "frame";
            if (ev.has_mode) {
                row.mode = std::string(waveformLabel(ev.waveform)) + " " +
                           modulationToString(ev.modulation) + " " + codeRateToString(ev.code_rate);
            }
            row.snr = oneDecimal(ev.snr_db, " dB");
            row.cfo = oneDecimal(ev.cfo_hz, " Hz");
            if (ev.has_frame_type && protocol::v2::isDataFrame(ev.frame_type)) {
                // A DATA frame's bytes are a fragment of a message, block or file: the reassembled
                // object has its own row (MESSAGE, DATA, FILE), so no raw preview here.
                row.details = row.what + " " + row.from + " -> " + row.to + " seq " +
                              std::to_string(ev.seq) + ", " + std::to_string(ev.payload_bytes) +
                              " bytes";
            } else {
                // The summary carries a seq only where it means something
                // (monitorFrameSeqMeaningful: not on TURNOVER / TURN_REQUEST, DISCONNECT, ...).
                row.details = printable(ev.summary);
                for (uint32_t h : {ev.from_hash, ev.to_hash}) {
                    auto it = names_.find(h);
                    if (it != names_.end()) replaceAll(row.details, sharpOf(h), it->second);
                }
            }
            if (ev.has_frame_type) {
                noteStation(ev, row.from, utc_ms, time, row.mode);
                if (ev.has_copy) {
                    if (SessionRow* s = findSession(ev.from_hash, ev.to_hash)) {
                        noteSessionCopy(*s, ev);
                        if (!row.mode.empty()) s->mode = row.mode;
                    }
                }
            } else {
                row.from.clear();
                row.to.clear();
            }
            break;
        }
        case MonitorEvent::Kind::Identified:
            identifyAlias(ev.alias_from_hash, ev.alias_from, ev.from_hash, ev.from);
            identifyAlias(ev.alias_to_hash, ev.alias_to, ev.to_hash, ev.to);
            row.kind = RowKind::Session;
            row.what = "IDENTIFIED";
            row.details = printable(ev.alias_from) + " -> " + printable(ev.alias_to) + " is " +
                          row.from + " -> " + row.to;
            break;
        case MonitorEvent::Kind::SessionStart: {
            row.kind = RowKind::Session;
            row.what = "SESSION";
            row.details = "session " + row.from + " -> " + row.to +
                          (ev.joined ? " joined mid-QSO (its start was not heard)" : " started");
            SessionRow s;
            s.initiator = ev.from_hash;
            s.responder = ev.to_hash;
            s.initiator_name = ev.from;
            s.responder_name = ev.to;
            s.start_t_ms = ev.t_ms;
            s.start_utc_ms = utc_ms;
            sessions_.push_back(std::move(s));
            while (sessions_.size() > kMaxSessions) sessions_.pop_front();
            break;
        }
        case MonitorEvent::Kind::SessionEnd: {
            row.kind = RowKind::Session;
            row.what = "END";
            row.details = "session " + row.from + " -> " + row.to + " ended" +
                          (ev.text.empty() ? std::string() : ": " + printable(ev.text));
            if (ev.has_copy) {
                row.details += " (" + std::to_string(ev.copy_frames) + " frames copied, " +
                               std::to_string(ev.copy_missed) + " missed, " +
                               duration(ev.session_ms) + ")";
            }
            SessionRow* s = findSession(ev.from_hash, ev.to_hash);
            if (s && !s->ended) {
                s->ended = true;
                s->reason = printable(ev.text);
                if (ev.has_copy) {
                    noteSessionCopy(*s, ev);
                } else {
                    s->session_ms = ev.t_ms - s->start_t_ms;
                }
            }
            break;
        }
        case MonitorEvent::Kind::Message:
            row.kind = RowKind::Message;
            row.what = "MESSAGE";
            row.details = printable(ev.text);
            break;
        case MonitorEvent::Kind::Binary:
            row.kind = RowKind::Data;
            row.what = "DATA";
            row.details = std::to_string(ev.payload_bytes) + " bytes (binary, not shown)";
            break;
        case MonitorEvent::Kind::FileProgress: {
            row.kind = RowKind::File;
            row.what = "FILE";
            row.file_key = std::to_string(ev.from_hash) + "|" + std::to_string(ev.to_hash) + "|" +
                           std::to_string(ev.file_id) + "|" + ev.file_name;
            row.file_open = ev.file_state == MonitorEvent::FileState::Receiving;
            row.details = printable(ev.file_name) + ": " +
                          fileStateText(ev.file_state, ev.file_received, ev.file_wire_size,
                                        ev.file_holes, ev.file_compressed) +
                          (ev.file_error.empty() ? std::string() : " - " + printable(ev.file_error));
            addFile(ev, row.from, row.to, utc_ms);
            // One row per transfer: its progress updates the row while it is still in the log.
            for (auto it = rows_.rbegin(); it != rows_.rend(); ++it) {
                if (it->kind == RowKind::File && it->file_open && it->file_key == row.file_key) {
                    it->time = row.time;
                    it->utc_ms = row.utc_ms;
                    it->details = row.details;
                    it->file_open = row.file_open;
                    return;
                }
            }
            break;
        }
    }
    push(std::move(row));
}

void MonitorWindow::clear() {
    rows_.clear();
    sessions_.clear();
    stations_.clear();
    names_.clear();
    files_.clear();  // a save in progress keeps its own reference to the bytes
    kept_bytes_ = 0;
}

std::string MonitorWindow::interceptDirectory() const {
    return (std::filesystem::path(save_dir_.empty() ? "." : save_dir_) / "monitor").string();
}

void MonitorWindow::addFile(const MonitorEvent& ev, const std::string& from, const std::string& to,
                            int64_t utc_ms) {
    const std::string key = std::to_string(ev.from_hash) + "|" + std::to_string(ev.to_hash) + "|" +
                            std::to_string(ev.file_id) + "|" + ev.file_name;
    FileEntry* f = nullptr;
    for (auto it = files_.rbegin(); it != files_.rend(); ++it) {
        if (it->key == key && it->state == MonitorEvent::FileState::Receiving) {
            f = &*it;
            break;
        }
    }
    if (f == nullptr) {
        while (files_.size() >= kMaxFiles) {
            releaseFile(files_.front());
            files_.pop_front();
        }
        FileEntry e;
        e.id = next_file_id_++;
        e.key = key;
        e.from_hash = ev.from_hash;
        e.to_hash = ev.to_hash;
        e.name = ev.file_name;
        e.first_utc_ms = utc_ms;
        files_.push_back(std::move(e));
        f = &files_.back();
    }
    f->from = from;
    f->to = to;
    f->last_utc_ms = utc_ms;
    f->size = ev.file_size;
    f->received = ev.file_received;
    f->wire_size = ev.file_wire_size;
    f->holes = ev.file_holes;
    f->compressed = ev.file_compressed;
    f->state = ev.file_state;
    f->error = ev.file_error;
    if (ev.file_state != MonitorEvent::FileState::Verified || !ev.file_data) return;
    f->data = ev.file_data;
    kept_bytes_ += f->data->size();
    f->text = looksLikeText(*f->data);
    if (auto_save_) {
        const int64_t now_ms = std::chrono::duration_cast<std::chrono::milliseconds>(
                                   std::chrono::steady_clock::now().time_since_epoch())
                                   .count();
        if (auto_save_budget_.take(f->data->size(), now_ms)) {
            startFileSave(*f);
        } else {
            f->save_error = "auto-save paused: " + sizeText(auto_save_budget_.cap()) +
                            " saved in the last hour (Save still works)";
        }
    }
    if (auto_view_ && !auto_view_done_ && f->text) {
        openView(*f);
        auto_view_done_ = true;
    }
    boundKeptBytes();  // may release older files' bytes (never the newest's)
}

void MonitorWindow::releaseFile(FileEntry& f) {
    if (!f.data) return;
    kept_bytes_ -= std::min(kept_bytes_, f.data->size());
    f.data.reset();  // a save in progress keeps its own reference until it is written
    f.released = true;
}

// Verified files' bytes, kMaxKeptFileBytes between them: the oldest go first (their rows stay).
void MonitorWindow::boundKeptBytes() {
    for (FileEntry& f : files_) {
        if (kept_bytes_ <= kMaxKeptFileBytes) return;
        if (&f != &files_.back()) releaseFile(f);
    }
}

void MonitorWindow::startFileSave(FileEntry& f) {
    if (!f.data || f.saving) return;
    f.saving = true;
    f.save_error.clear();
    // The name is built here, never taken from the air: <UTC>_<FROM>-<TO>_<sanitized name>.
    file_saver_.save(interceptDirectory(), interceptedFileName(f.last_utc_ms, f.from, f.to, f.name),
                     f.data, f.id);
}

void MonitorWindow::pollFileSaves() {
    for (InterceptedSave& r : file_saver_.poll()) {
        for (FileEntry& f : files_) {
            if (f.id != r.tag) continue;
            f.saving = false;
            if (r.ok) {
                f.saved_path = r.path;
                f.save_error.clear();
            } else {
                f.save_error = r.error + " (" + r.path + ")";
            }
            break;
        }
    }
}

void MonitorWindow::openView(const FileEntry& f) {
    if (!f.data) return;
    view_open_ = true;
    view_place_ = true;
    view_title_ = printable(f.name) + "   " + nameOf(f.from, f.from_hash) + " -> " +
                  nameOf(f.to, f.to_hash);
    view_text_ = textPreview(*f.data, kTextProbeBytes);
    view_shown_bytes_ = std::min(f.data->size(), kTextProbeBytes);
    view_total_bytes_ = f.data->size();
}

void MonitorWindow::renderView() {
    if (!view_open_) return;
    if (view_place_ && view_area_w_ > 0.0f && view_area_h_ > 0.0f) {
        // Over the log's right part (the From / To / What columns stay readable); movable after.
        const float w = std::max(320.0f, view_area_w_ * 0.62f);
        ImGui::SetNextWindowPos(ImVec2(view_area_x_ + view_area_w_ - w, view_area_y_), ImGuiCond_Always);
        ImGui::SetNextWindowSize(ImVec2(w, std::max(160.0f, view_area_h_)), ImGuiCond_Always);
        view_place_ = false;
    }
    ImGui::SetNextWindowBgAlpha(1.0f);
    if (!ImGui::Begin("Intercepted file (read-only)###monitor_file_view", &view_open_)) {
        ImGui::End();
        return;
    }
    ImGui::TextUnformatted(view_title_.c_str());
    if (view_shown_bytes_ < view_total_bytes_) {
        ImGui::TextDisabled("the first %s of %s shown", sizeText(view_shown_bytes_).c_str(),
                            sizeText(view_total_bytes_).c_str());
    } else {
        ImGui::TextDisabled("%s, CRC OK (integrity only: the sender is not authenticated)",
                            sizeText(view_total_bytes_).c_str());
    }
    if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kCrcOkMeaning);
    ImGui::TextDisabled("Shown as plain text: control and invisible characters appear as \\x.. / \\u....");
    // Read-only: ImGui never writes the buffer.
    ImGui::InputTextMultiline("##monitor_file_text", view_text_.data(), view_text_.size() + 1,
                              ImVec2(-FLT_MIN, -FLT_MIN), ImGuiInputTextFlags_ReadOnly);
    ImGui::End();
}

void MonitorWindow::renderFiles(const Activity& a, float height) {
    ImGui::TextDisabled("Files intercepted");
    ImGui::SameLine();
    bool auto_save = auto_save_;
    if (ImGui::Checkbox("Auto-save intercepted files", &auto_save)) {
        auto_save_ = auto_save;
        if (on_auto_save_changed_) on_auto_save_changed_(auto_save_);
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Each file whose CRC32 matches is saved as it completes to\n%s\n"
                          "named <UTC>_<FROM>-<TO>_<name> (the name heard, made safe; a file\n"
                          "already there is never overwritten), marked as downloaded (quarantined)\n"
                          "and never opened. At most %s an hour.\n\n%s",
                          interceptDirectory().c_str(), sizeText(auto_save_budget_.cap()).c_str(),
                          kCrcOkMeaning);
    }
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##monitor_files", 7, flags, ImVec2(0, height))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    const ImGuiTableColumnFlags fixed = ImGuiTableColumnFlags_WidthFixed;
    ImGui::TableSetupColumn("UTC", fixed, columnWidth({"00:00:00Z"}));
    ImGui::TableSetupColumn("From -> To", fixed, columnWidth({"WW0WWW-15 -> WW0WWW-15"}));
    ImGui::TableSetupColumn("Name", fixed, columnWidth({"a_file_name_of_some_length.txt"}));
    ImGui::TableSetupColumn("Size", fixed, columnWidth({"999.9 KB", "Size"}));
    ImGui::TableSetupColumn("Heard", fixed, columnWidth({"100 % (99 holes)"}));
    ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableSetupColumn("##actions", fixed,
                            columnWidth({"Saved View"}) + ImGui::GetStyle().FramePadding.x * 4.0f);
    ImGui::TableHeadersRow();
    const ImVec4 green(0.45f, 1.0f, 0.45f, 1.0f);
    const ImVec4 red(1.0f, 0.35f, 0.3f, 1.0f);
    const ImVec4 orange(1.0f, 0.6f, 0.2f, 1.0f);
    for (FileEntry& f : files_) {
        ImGui::PushID(static_cast<int>(f.id));
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        ImGui::TextUnformatted(utcClock(f.last_utc_ms).c_str());
        ImGui::TableSetColumnIndex(1);
        stationPair(nameOf(f.from, f.from_hash), nameOf(f.to, f.to_hash));
        ImGui::TableSetColumnIndex(2);
        const std::string name = printable(f.name);
        const std::string exec_type = ultra::protocol::executableFileType(f.name);
        if (exec_type.empty()) {
            ImGui::TextUnformatted(name.c_str());
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", name.c_str());
        } else {
            // An executable, script or active-content type: flagged; never opened here.
            ImGui::TextColored(orange, "%s [executable]", name.c_str());
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("%s\n%s is an executable or script type. The modem never opens\n"
                                  "it; a saved copy is quarantined. The sender is not\n"
                                  "authenticated; callsigns can be faked.",
                                  name.c_str(), exec_type.c_str());
            }
        }
        ImGui::TableSetColumnIndex(3);
        ImGui::TextUnformatted(sizeText(f.size).c_str());
        if (ImGui::IsItemHovered()) {
            if (f.compressed && f.wire_size > 0) {
                ImGui::SetTooltip("%u bytes, sent compressed: %u bytes on the air",
                                  static_cast<unsigned>(f.size), static_cast<unsigned>(f.wire_size));
            } else {
                ImGui::SetTooltip("%u bytes", static_cast<unsigned>(f.size));
            }
        }
        ImGui::TableSetColumnIndex(4);
        if (f.wire_size > 0) {
            const double pct = 100.0 * static_cast<double>(std::min(f.received, f.wire_size)) /
                               static_cast<double>(f.wire_size);
            const std::string holes = f.holes > 0 ? " (" + holesText(f.holes) + ")" : std::string();
            ImGui::Text("%.0f %%%s", pct, holes.c_str());
        } else {
            ImGui::Text("%s", sizeText(f.received).c_str());
        }
        ImGui::TableSetColumnIndex(5);
        const std::string state =
            fileStateText(f.state, f.received, f.wire_size, f.holes, f.compressed);
        switch (f.state) {
            case MonitorEvent::FileState::Verified:
                ImGui::TextColored(green, "%s", state.c_str());
                break;
            case MonitorEvent::FileState::Failed:
                ImGui::TextColored(red, "%s", state.c_str());
                break;
            case MonitorEvent::FileState::Incomplete:
                ImGui::TextColored(orange, "%s", state.c_str());
                break;
            case MonitorEvent::FileState::Receiving:
                if (!a.running) {
                    ImGui::TextDisabled("stopped (monitor off): %s", state.c_str());
                } else {
                    ImGui::TextUnformatted(state.c_str());
                }
                break;
        }
        if (ImGui::IsItemHovered()) {
            std::string tip = state;
            if (f.state == MonitorEvent::FileState::Verified) tip += "\n" + std::string(kCrcOkMeaning);
            if (!f.error.empty()) tip += "\n" + printable(f.error);
            if (!f.saved_path.empty()) tip += "\nsaved as " + f.saved_path;
            if (!f.save_error.empty()) tip += "\nnot saved: " + f.save_error;
            ImGui::SetTooltip("%s", tip.c_str());
        }
        ImGui::TableSetColumnIndex(6);
        if (f.data) {
            if (f.saving) {
                ImGui::BeginDisabled();
                ImGui::SmallButton("Saving");
                ImGui::EndDisabled();
            } else if (ImGui::SmallButton(f.saved_path.empty() ? "Save" : "Saved")) {
                startFileSave(f);
            }
            if (ImGui::IsItemHovered()) {
                const std::string tip = f.saved_path.empty()
                                            ? "Save to " + interceptDirectory()
                                            : "Saved as " + f.saved_path + "\nClick: save another copy";
                ImGui::SetTooltip("%s", tip.c_str());
            }
            if (f.text) {
                ImGui::SameLine();
                if (ImGui::SmallButton("View")) openView(f);
            }
        } else if (f.released) {
            ImGui::TextDisabled("%s", f.saved_path.empty() ? "released" : "saved");
            if (ImGui::IsItemHovered()) {
                const std::string tip =
                    "Its bytes were released to bound memory (newer files keep theirs)" +
                    (f.saved_path.empty() ? std::string() : ";\nsaved as " + f.saved_path);
                ImGui::SetTooltip("%s", tip.c_str());
            }
        }
        if (!f.save_error.empty()) {
            ImGui::SameLine();
            ImGui::TextColored(red, "!");
            if (ImGui::IsItemHovered()) ImGui::SetTooltip("not saved: %s", f.save_error.c_str());
        }
        ImGui::PopID();
    }
    ImGui::EndTable();
}

std::string MonitorWindow::logText(int64_t saved_utc_ms) const {
    // Fixed columns: the widest callsign or hash, frame type, mode as the window shows them.
    std::string text = "# ProjectUltra monitor log, saved " + utcDateTime(saved_utc_ms) +
                       ". Times are UTC, when the audio was heard.\n"
                       "# ~CALL: a callsign remembered from an earlier session (matched by its 24-bit\n"
                       "# address hash), not heard on the air since the monitor started.\n";
    text += "# " + padded("time (UTC)", 20) + padded("from", 9) + padded("to", 9) +
            padded("what", 12) + padded("mode", 20) + padded("SNR", 8) + padded("CFO", 9) +
            "details\n";
    text.reserve(text.size() + rows_.size() * 128);
    for (const Row& r : rows_) {
        if (!show_frames_ && (r.kind == RowKind::Frame || r.kind == RowKind::Ping)) continue;
        text += "  " + padded(utcDateTime(r.utc_ms), 20) + padded(r.from, 9) + padded(r.to, 9) +
                padded(r.what, 12) + padded(r.mode, 20) + padded(r.snr, 8) + padded(r.cfo, 9) +
                r.details + "\n";
    }
    return text;
}

void MonitorWindow::startSave() {
    const int64_t now = utcNowMs();
    const std::string name = "ultra_monitor_" + utcFileStamp(now) + ".txt";
    // The text is built here (bounded: kMaxRows lines); the disk is the writer thread's.
    if (log_file_.start(save_dir_, name, logText(now))) {
        save_status_ = "saving " + name + "...";
        save_failed_ = false;
    }
}

void MonitorWindow::renderLog(float height) {
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_Resizable |
                                  ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##monitor_log", 8, flags, ImVec2(0, height))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    // Fixed widths from the widest value each column shows (a 9-character callsign, a hash, the
    // longest frame type and mode); Details takes the rest.
    const ImGuiTableColumnFlags fixed = ImGuiTableColumnFlags_WidthFixed;
    const float station_w = columnWidth({"0x000000", "WW0WWW-15", "From"});
    ImGui::TableSetupColumn("UTC", fixed, columnWidth({"00:00:00Z"}));
    ImGui::TableSetupColumn("From", fixed, station_w);
    ImGui::TableSetupColumn("To", fixed, station_w);
    ImGui::TableSetupColumn("What", fixed, columnWidth({"TURN_REQUEST", "PING 500 Hz", "CONNECT_ACK"}));
    ImGui::TableSetupColumn("Mode", fixed, columnWidth({"MC-DPSK 16FSK-F R1/4", "OFDM 500 256QAM R3/4"}));
    ImGui::TableSetupColumn("SNR", fixed, columnWidth({"-99.9 dB"}));
    ImGui::TableSetupColumn("CFO", fixed, columnWidth({"-999.9 Hz"}));
    ImGui::TableSetupColumn("Details", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();

    // The rows shown (Show frames off: sessions, messages, data and files only).
    std::vector<const Row*> shown;
    shown.reserve(rows_.size());
    for (const Row& r : rows_) {
        if (!show_frames_ && (r.kind == RowKind::Frame || r.kind == RowKind::Ping)) continue;
        shown.push_back(&r);
    }
    ImGuiListClipper clipper;
    clipper.Begin(static_cast<int>(shown.size()));
    while (clipper.Step()) {
        for (int i = clipper.DisplayStart; i < clipper.DisplayEnd; ++i) {
            const Row& r = *shown[static_cast<size_t>(i)];
            ImGui::TableNextRow();
            ImGui::PushStyleColor(ImGuiCol_Text, colorOf(static_cast<uint8_t>(r.kind)));
            const std::string* cells[] = {&r.time, &r.from, &r.to, &r.what,
                                          &r.mode, &r.snr,  &r.cfo, &r.details};
            for (int c = 0; c < 8; ++c) {
                ImGui::TableSetColumnIndex(c);
                if (c == 1 || c == 2) {
                    stationText(*cells[c]);
                } else {
                    ImGui::TextUnformatted(cells[c]->c_str());
                }
            }
            ImGui::PopStyleColor();
        }
    }
    clipper.End();
    if (follow_tail_ && scroll_pending_) ImGui::SetScrollHereY(1.0f);
    scroll_pending_ = false;
    ImGui::EndTable();
}

void MonitorWindow::renderSessions(const Activity& a, float height) {
    ImGui::TextDisabled("Sessions");
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##monitor_sessions", 7, flags, ImVec2(0, height))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    const ImGuiTableColumnFlags fixed = ImGuiTableColumnFlags_WidthFixed;
    ImGui::TableSetupColumn("Session", fixed, columnWidth({"WW0WWW-15 -> WW0WWW-15", "Session"}));
    ImGui::TableSetupColumn("Started", fixed, columnWidth({"00:00:00Z", "Started"}));
    ImGui::TableSetupColumn("Length", fixed, columnWidth({"00:00:00", "Length"}));
    ImGui::TableSetupColumn("Last mode", fixed, columnWidth({"MC-DPSK 16FSK-F R1/4", "OFDM 500 256QAM R3/4"}));
    ImGui::TableSetupColumn("Copied", fixed, columnWidth({"999999", "Copied"}));
    ImGui::TableSetupColumn("Missed", fixed, columnWidth({"999999", "Missed"}));
    ImGui::TableSetupColumn("State", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableNextRow(ImGuiTableRowFlags_Headers);
    const char* headers[] = {"Session", "Started", "Length", "Last mode", "Copied", "Missed", "State"};
    for (int c = 0; c < 7; ++c) {
        ImGui::TableSetColumnIndex(c);
        ImGui::TableHeader(headers[c]);
        if (c == 4 && ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Frames of the session this monitor decoded, both directions\n"
                              "(control frames and resends included).");
        } else if (c == 5 && ImGui::IsItemHovered()) {
            ImGui::SetTooltip("Data frames this monitor can prove were sent and did not decode:\n"
                              "a gap in a sender's sequence numbers between frames it did decode.\n"
                              "What was sent before the first or after the last frame decoded is\n"
                              "not known, so not counted. A resend it copies later fills the gap.");
        }
    }
    for (const SessionRow& s : sessions_) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        stationPair(nameOf(s.initiator_name, s.initiator), nameOf(s.responder_name, s.responder));
        ImGui::TableSetColumnIndex(1);
        ImGui::TextUnformatted(utcClock(s.start_utc_ms).c_str());
        ImGui::TableSetColumnIndex(2);
        const int64_t length_ms = s.ended ? s.session_ms : a.audio_ms - s.start_t_ms;
        ImGui::TextUnformatted(duration(length_ms).c_str());
        ImGui::TableSetColumnIndex(3);
        ImGui::TextUnformatted(s.mode.c_str());
        ImGui::TableSetColumnIndex(4);
        ImGui::Text("%u", static_cast<unsigned>(s.frames));
        ImGui::TableSetColumnIndex(5);
        if (!s.has_copy) {
            ImGui::TextDisabled("-");
        } else if (s.missed > 0) {
            ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f), "%u", static_cast<unsigned>(s.missed));
        } else {
            ImGui::Text("0");
        }
        ImGui::TableSetColumnIndex(6);
        if (s.ended) {
            ImGui::TextDisabled("ended%s%s", s.reason.empty() ? "" : ": ", s.reason.c_str());
        } else {
            ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f), "on the air");
        }
    }
    ImGui::EndTable();
}

void MonitorWindow::renderStations() {
    ImGui::TextDisabled("Stations heard");
    const ImGuiTableFlags flags = ImGuiTableFlags_ScrollY | ImGuiTableFlags_RowBg |
                                  ImGuiTableFlags_BordersInnerV | ImGuiTableFlags_SizingFixedFit;
    if (!ImGui::BeginTable("##monitor_stations", 5, flags, ImVec2(0, 0))) return;
    ImGui::TableSetupScrollFreeze(0, 1);
    const ImGuiTableColumnFlags fixed = ImGuiTableColumnFlags_WidthFixed;
    ImGui::TableSetupColumn("Station", fixed, columnWidth({"0x000000", "WW0WWW-15", "Station"}));
    ImGui::TableSetupColumn("Last heard", fixed, columnWidth({"00:00:00Z", "Last heard"}));
    ImGui::TableSetupColumn("Best SNR", fixed, columnWidth({"-99.9 dB", "Best SNR"}));
    ImGui::TableSetupColumn("Frames", fixed, columnWidth({"999999", "Frames"}));
    ImGui::TableSetupColumn("Last mode", ImGuiTableColumnFlags_WidthStretch);
    ImGui::TableHeadersRow();
    for (const auto& [name, s] : stations_) {
        ImGui::TableNextRow();
        ImGui::TableSetColumnIndex(0);
        stationText(name);
        ImGui::TableSetColumnIndex(1);
        ImGui::TextUnformatted(s.last_heard.c_str());
        ImGui::TableSetColumnIndex(2);
        if (s.has_snr) {
            ImGui::Text("%.1f dB", static_cast<double>(s.best_snr_db));
        } else {
            ImGui::TextDisabled("-");
        }
        ImGui::TableSetColumnIndex(3);
        ImGui::Text("%llu", static_cast<unsigned long long>(s.frames));
        ImGui::TableSetColumnIndex(4);
        ImGui::TextUnformatted(s.last_mode.c_str());
    }
    ImGui::EndTable();
}

void MonitorWindow::render(bool* open, const Activity& a) {
    // First use: 980 x 560, inside the app's window (a small screen shows it whole, not cut off).
    const ImVec2 display = ImGui::GetIO().DisplaySize;
    const float margin = 20.0f;
    ImGui::SetNextWindowPos(ImVec2(margin, margin), ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowSize(ImVec2(std::max(480.0f, std::min(980.0f, display.x - 2.0f * margin)),
                                    std::max(320.0f, std::min(560.0f, display.y - 2.0f * margin))),
                             ImGuiCond_FirstUseEver);
    ImGui::SetNextWindowBgAlpha(1.0f);  // opaque: the main screen must not show through the log
    if (!ImGui::Begin("Monitor", open)) {
        ImGui::End();
        return;
    }
    const ImVec2 content_top = ImGui::GetCursorScreenPos();
    view_area_x_ = content_top.x;
    view_area_y_ = content_top.y;
    view_area_w_ = ImGui::GetContentRegionAvail().x;
    // Channel activity.
    if (!a.running) {
        ImGui::TextDisabled("Monitor off");
    } else if (a.channel_busy) {
        const double busy_s =
            a.busy_since_ms >= 0 ? static_cast<double>(a.audio_ms - a.busy_since_ms) / 1000.0 : 0.0;
        if (a.last_decode_ms >= a.busy_since_ms && a.busy_since_ms >= 0) {
            ImGui::TextColored(ImVec4(0.45f, 1.0f, 0.45f, 1.0f), "Signal on the air %.1f s: decoding",
                               busy_s);
        } else {
            ImGui::TextColored(ImVec4(1.0f, 0.6f, 0.2f, 1.0f),
                               "Signal on the air %.1f s: busy, not decoded yet", busy_s);
            if (ImGui::IsItemHovered()) {
                ImGui::SetTooltip("Something is on the frequency and nothing in it has decoded:\n"
                                  "another mode, a station too weak, or a frame still arriving\n"
                                  "(a frame reports when its last symbol is in).");
            }
        }
    } else {
        ImGui::TextDisabled("Quiet");
    }
    ImGui::SameLine();
    ImGui::TextDisabled("| %zu session%s followed | %.0f s heard", a.sessions,
                        a.sessions == 1 ? "" : "s", static_cast<double>(a.audio_ms) / 1000.0);
    if (a.dropped_audio_s > 0.0 || a.dropped_events > 0) {
        ImGui::SameLine();
        ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "| fell behind: %.1f s audio, %llu events",
                           a.dropped_audio_s, static_cast<unsigned long long>(a.dropped_events));
    }

    if (ImGui::Button("Clear")) clear();
    ImGui::SameLine();
    ImGui::Checkbox("Follow tail", &follow_tail_);
    ImGui::SameLine();
    ImGui::Checkbox("Show frames", &show_frames_);
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Off: sessions, messages, data blocks and files only.");
    }
    ImGui::SameLine();
    // Save log: the text is built on this thread (bounded), the file written on the writer's.
    if (auto done = log_file_.poll()) {
        save_failed_ = !done->ok;
        save_status_ = done->ok ? "saved " + done->path : "not saved: " + done->error + " (" + done->path + ")";
    }
    if (log_file_.busy()) {
        ImGui::BeginDisabled();
        ImGui::Button("Saving...");
        ImGui::EndDisabled();
    } else if (ImGui::Button("Save log")) {
        startSave();
    }
    if (ImGui::IsItemHovered()) {
        ImGui::SetTooltip("Writes the log as shown (UTC, with the date) to a new text file in\n%s",
                          save_dir_.empty() ? "the working directory" : save_dir_.c_str());
    }
    ImGui::SameLine();
    if (!save_status_.empty()) {
        if (save_failed_) {
            ImGui::TextColored(ImVec4(1.0f, 0.35f, 0.3f, 1.0f), "%s", save_status_.c_str());
        } else {
            ImGui::TextDisabled("%s", save_status_.c_str());
        }
    } else {
        ImGui::TextDisabled("Data blocks show their size only; a file whose CRC matches can be saved.");
        if (ImGui::IsItemHovered()) ImGui::SetTooltip("%s", kCrcOkMeaning);
    }
    pollFileSaves();

    // Log, files and sessions (a header and up to four rows before each scrolls), stations.
    const float line = ImGui::GetTextLineHeightWithSpacing();
    const size_t session_rows = std::min<size_t>(std::max<size_t>(sessions_.size(), 1), 4);
    const float sessions_h = line * (static_cast<float>(session_rows) + 1.6f);
    const size_t file_rows = std::min<size_t>(std::max<size_t>(files_.size(), 1), 4);
    const float files_h = line * (static_cast<float>(file_rows) + 1.6f);
    const float avail = ImGui::GetContentRegionAvail().y;
    const float log_h = std::max(line * 6.0f, (avail - sessions_h - files_h - line * 3.0f) * 0.7f);
    renderLog(log_h);
    view_area_h_ = ImGui::GetCursorScreenPos().y - view_area_y_;
    renderFiles(a, files_h);
    renderSessions(a, sessions_h);
    renderStations();
    ImGui::End();
    renderView();
}

}  // namespace gui
}  // namespace ultra
