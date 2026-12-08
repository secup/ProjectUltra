#pragma once

// MONITOR lines: what a TNC in MONITOR ON reports to its host on the command port, one line per
// event of the monitor station (docs/TNC_INTERFACE.md, "Monitoring the frequency"). Pure: CTest
// pins the format.
//
//   MONITOR PING  <utc> snr=<dB|-> cfo=<Hz|-> bw=<2300|500>
//   MONITOR START <utc> <initiator> <responder>
//   MONITOR END   <utc> <initiator> <responder> copied=<n|-> missed=<n|-> dur=<s|-> <reason>
//   MONITOR FRAME <utc> <from> <to> <type> seq=<n> bytes=<n> mode=<waveform> mod=<m> rate=<r>
//                 snr=<dB|-> cfo=<Hz|->
//   MONITOR MSG   <utc> <from> <to> <text>
//   MONITOR DATA  <utc> <from> <to> <bytes>
//   MONITOR FILE  <utc> <from> <to> receiving heard=<n>/<m|?> holes=<n> size=<n> <name>
//   MONITOR FILE  <utc> <from> <to> complete crc=<ok|fail> size=<n> <name>
//   MONITOR FILE  <utc> <from> <to> incomplete heard=<n>/<m|?> holes=<n> size=<n> <name>
//   MONITOR SAVED <utc> <from> <to> <path>
//   MONITOR SAVEFAIL <utc> <from> <to> <reason>
//   MONITOR LOST  <utc> events=<n> samples=<n>
//
// <utc>: when the event's audio was heard, HH:MM:SSZ (monitor_utc.hpp; - when not known).
// seq: the frame's sequence number; - for DISCONNECT and its ACK (they carry the 0xFFFF sentinel).
// END: the session's copy (MonitorCopyTally) - frames decoded, DATA sequence numbers proven sent and
// not decoded, and its length in seconds. A station: its callsign, or 0x and the 6-hex-digit hash of
// one never heard in a CONNECT / CONNECT_ACK (as INCOMING writes it); one the callbook remembers for
// that hash (INV-CALLBOOK-001): 0x<hash>~<callsign>, remembered, not heard; a direction known by its
// CRC seed alone: its placeholder, ?N. The last field of END, MSG,
// FILE, SAVED and SAVEFAIL is the rest of the line (control characters become spaces).
// FILE (interception, INV-MONITOR-INTERCEPT-001): a transfer's progress while it is heard
// (receiving: distinct bytes heard of its bytes on the air - ? until a compressed transfer's last
// chunk is heard - and the gaps between them), then its final state once: complete crc=ok (every
// byte heard, inflated if it was sent compressed, its CRC32 the sender's), complete crc=fail (every
// byte heard, and its CRC32 or inflation says it is not the sender's file), or incomplete (it ended
// - the session ended, its sender started another file - without every byte heard; nothing is filled
// or guessed). size: the original file's size (FILE_START). Never another station's raw bytes on
// either port: a binary block is its size, a file its name, progress and state. With MONITOR SAVE
// <dir> a file whose CRC matches is written to <dir> under interceptedFileName (monitor_files.hpp; never the
// name off the air) and SAVED gives its path, SAVEFAIL why it was not written.

#include "gui/modem/monitor_files.hpp"
#include "gui/modem/monitor_station.hpp"

#include <cstdint>
#include <string>

namespace ultra::tnc {

// "" when the event has no line (a front-end-only event).
std::string formatMonitorLine(const gui::MonitorEvent& event);

// A MONITOR SAVED / SAVEFAIL line: the write of a file whose CRC matched (`file`: its FileProgress event).
std::string formatMonitorSaveLine(const gui::MonitorEvent& file, const gui::InterceptedSave& save);

// A MONITOR LOST line: the monitor's cumulative drops (events the TNC did not drain in time, audio
// it could not keep up with).
std::string formatMonitorLostLine(int64_t utc_ms, uint64_t events_dropped, uint64_t samples_dropped);

}  // namespace ultra::tnc
