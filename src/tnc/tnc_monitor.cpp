// tnc_monitor.cpp - MONITOR command-port lines (tnc_monitor.hpp).

#include "tnc/tnc_monitor.hpp"

#include "gui/modem/monitor_utc.hpp"
#include "protocol/frame_v2.hpp"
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

// A station as a token: its callsign, else 0x and its hash (the INCOMING convention).
std::string station(const std::string& name, uint32_t hash) {
    if (!name.empty() && name[0] != '#') {
        std::string out;
        for (char c : name) out += (static_cast<unsigned char>(c) <= ' ') ? '_' : c;
        return out;
    }
    char buf[16];
    std::snprintf(buf, sizeof(buf), "0x%06X", static_cast<unsigned>(hash & 0xFFFFFFu));
    return buf;
}

// The rest of a line: printable, one line.
std::string restOfLine(const std::string& text) {
    std::string out = text;
    for (char& c : out) {
        const auto u = static_cast<unsigned char>(c);
        if (u < 0x20 || u == 0x7F) c = ' ';
    }
    return out;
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
            return "MONITOR MSG " + t + " " + from + " " + to + " " + restOfLine(ev.text);
        case MonitorEvent::Kind::Binary:
            return "MONITOR DATA " + t + " " + from + " " + to + " " +
                   std::to_string(ev.payload_bytes);
        case MonitorEvent::Kind::FileProgress:
            return "MONITOR FILE " + t + " " + from + " " + to + " heard=" +
                   std::to_string(ev.file_received) + " of=" +
                   (ev.file_wire_size > 0 ? std::to_string(ev.file_wire_size) : std::string("?")) +
                   " size=" + std::to_string(ev.file_size) + " " +
                   (ev.file_complete ? "COMPLETE" : "PARTIAL") + " " +
                   (ev.file_name.empty() ? std::string("-") : restOfLine(ev.file_name));
    }
    return {};
}

std::string formatMonitorLostLine(int64_t utc_ms, uint64_t events_dropped, uint64_t samples_dropped) {
    return "MONITOR LOST " + gui::utcClock(utc_ms) + " events=" + std::to_string(events_dropped) +
           " samples=" + std::to_string(samples_dropped);
}

}  // namespace ultra::tnc
