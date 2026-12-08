// tnc_monitor.cpp - MONITOR command-port lines (tnc_monitor.hpp).

#include "tnc/tnc_monitor.hpp"

#include "gui/modem/monitor_utc.hpp"
#include "protocol/frame_v2.hpp"
#include "ultra/display_safe.hpp"
#include "ultra/types.hpp"

#include <cmath>
#include <cstdio>

namespace ultra::tnc {

namespace {

using gui::MonitorEvent;

// A session's copy (MonitorCopyTally): copied=<n> missed=<n> dur=<s>, - when not known.
std::string copyFields(const MonitorEvent& ev) {
    if (!ev.has_copy) return "copied=- missed=- dur=-";
    return "copied=" + std::to_string(ev.copy_frames) + " missed=" + std::to_string(ev.copy_missed) +
           " dur=" + std::to_string((ev.session_ms + 500) / 1000);
}

std::string decibelsOrDash(float v) {
    if (!std::isfinite(v)) return "-";
    char buf[32];
    std::snprintf(buf, sizeof(buf), "%.1f", static_cast<double>(v));
    return buf;
}

// A placeholder address the monitor drew for a direction known by its CRC seed alone: "?" and its
// number (MonitorStation::nameOf). The monitor's own token, never off the air: shown as it is.
bool monitorPlaceholder(const std::string& name) {
    if (name.size() < 2 || name[0] != '?') return false;
    for (size_t i = 1; i < name.size(); ++i) {
        if (name[i] < '0' || name[i] > '9') return false;
    }
    return true;
}

std::string hexOf(uint32_t hash) {
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%06X", static_cast<unsigned>(hash & 0xFFFFFFu));
    return buf;
}

// A station as a token: its callsign, else 0x and its hash (the INCOMING convention). A callsign the
// callbook remembers for a hash never named on the air since the monitor started (INV-CALLBOOK-001)
// keeps the hash first: 0xHASH~CALL - what was heard, then the name it probably is.
std::string station(const std::string& name, uint32_t hash) {
    if (monitorPlaceholder(name)) return name;
    if (gui::monitorRememberedName(name)) {
        return hexOf(hash) + "~" + displaySafeCallsign(name.substr(1));  // INV-OFFAIR-001
    }
    if (!name.empty() && name[0] != '#') return displaySafeCallsign(name);  // INV-OFFAIR-001
    return hexOf(hash);
}

// The rest of a line: text off the air (a message, a file name) on one line, escaped - controls,
// bidi / format characters and bytes that are not UTF-8 shown as \xNN / \uXXXX (INV-OFFAIR-001).
std::string restOfLine(const std::string& text) { return displaySafe(text); }

// A message's text: its line breaks become spaces (as MSG RECEIVED writes a message), the rest escaped.
std::string messageLine(std::string text) {
    for (char& c : text) {
        if (c == '\r' || c == '\n') c = ' ';
    }
    return displaySafe(text);
}

std::string token(const char* s) {
    std::string out = s ? s : "-";
    for (char& c : out) {
        if (static_cast<unsigned char>(c) <= ' ') c = '_';
    }
    return out.empty() ? "-" : out;
}

}  // namespace

std::string formatMonitorLine(const MonitorEvent& ev) {
    const std::string t = gui::utcClock(ev.utc_ms);
    const std::string from = station(ev.from, ev.from_hash);
    const std::string to = station(ev.to, ev.to_hash);
    switch (ev.kind) {
        case MonitorEvent::Kind::Ping:
            return "MONITOR PING " + t + " snr=" + decibelsOrDash(ev.snr_db) +
                   " cfo=" + decibelsOrDash(ev.cfo_hz) + " bw=" + (ev.narrowband ? "500" : "2300");
        case MonitorEvent::Kind::SessionStart:
            // JOINED: the monitor heard none of the session's handshake (joined mid-QSO).
            return "MONITOR START " + t + " " + from + " " + to + (ev.joined ? " JOINED" : "");
        case MonitorEvent::Kind::Identified:
            // A direction followed by its CRC seed alone, under placeholder addresses (?N), is
            // from -> to.
            return "MONITOR IDENT " + t + " " + station(ev.alias_from, ev.alias_from_hash) + " " +
                   station(ev.alias_to, ev.alias_to_hash) + " " + from + " " + to;
        case MonitorEvent::Kind::SessionEnd:
            return "MONITOR END " + t + " " + from + " " + to + " " + copyFields(ev) + " " +
                   (ev.text.empty() ? std::string("-") : restOfLine(ev.text));
        case MonitorEvent::Kind::Frame: {
            const bool named = ev.has_frame_type;
            std::string line = "MONITOR FRAME " + t + " " + (named ? from : std::string("-")) + " " +
                               (named ? to : std::string("-")) + " " +
                               (named ? token(protocol::v2::frameTypeToString(ev.frame_type))
                                      : std::string("RAW"));
            // A seq only where the frame's builder sets one (monitorFrameSeqMeaningful): not on
            // TURNOVER / TURN_REQUEST (always 0) or DISCONNECT and its ACK (the 0xFFFF marker).
            const bool has_seq = named && gui::monitorFrameSeqMeaningful(ev.frame_type, ev.seq);
            line += " seq=" + (has_seq ? std::to_string(ev.seq) : std::string("-"));
            line += " bytes=" + std::to_string(ev.frame_bytes);
            if (ev.has_mode) {
                line += " mode=" + token(protocol::waveformModeToString(ev.waveform));
                line += " mod=" + token(modulationToString(ev.modulation));
                line += " rate=" + token(codeRateToString(ev.code_rate));
            } else {
                line += " mode=- mod=- rate=-";
            }
            line += " snr=" + decibelsOrDash(ev.snr_db) + " cfo=" + decibelsOrDash(ev.cfo_hz);
            return line;
        }
        case MonitorEvent::Kind::Message:
            return "MONITOR MSG " + t + " " + from + " " + to + " " + messageLine(ev.text);
        case MonitorEvent::Kind::Binary:
            return "MONITOR DATA " + t + " " + from + " " + to + " " +
                   std::to_string(ev.payload_bytes);
        case MonitorEvent::Kind::FileProgress: {
            const std::string name =
                ev.file_name.empty() ? std::string("-") : restOfLine(ev.file_name);
            const std::string size = " size=" + std::to_string(ev.file_size) + " ";
            const std::string heard =
                " heard=" + std::to_string(ev.file_received) + "/" +
                (ev.file_wire_size > 0 ? std::to_string(ev.file_wire_size) : std::string("?")) +
                " holes=" + std::to_string(ev.file_holes);
            const std::string head = "MONITOR FILE " + t + " " + from + " " + to;
            switch (ev.file_state) {
                case MonitorEvent::FileState::Verified:
                    return head + " complete crc=ok" + size + name;
                case MonitorEvent::FileState::Failed:
                    return head + " complete crc=fail" + size + name;
                case MonitorEvent::FileState::Incomplete:
                    return head + " incomplete" + heard + size + name;
                case MonitorEvent::FileState::Receiving:
                    break;
            }
            return head + " receiving" + heard + size + name;
        }
    }
    return {};
}

std::string formatMonitorSaveLine(const MonitorEvent& ev, const gui::InterceptedSave& save) {
    const std::string head = gui::utcClock(ev.utc_ms) + " " + station(ev.from, ev.from_hash) + " " +
                             station(ev.to, ev.to_hash) + " ";
    if (save.ok) return "MONITOR SAVED " + head + restOfLine(save.path);
    return "MONITOR SAVEFAIL " + head + restOfLine(save.error + " (" + save.path + ")");
}

std::string formatMonitorLostLine(int64_t utc_ms, uint64_t events_dropped, uint64_t samples_dropped) {
    return "MONITOR LOST " + gui::utcClock(utc_ms) + " events=" + std::to_string(events_dropped) +
           " samples=" + std::to_string(samples_dropped);
}

}  // namespace ultra::tnc
