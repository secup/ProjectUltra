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
//   MONITOR FILE  <utc> <from> <to> heard=<n> of=<n|?> size=<n> <PARTIAL|COMPLETE> <name>
//   MONITOR LOST  <utc> events=<n> samples=<n>
//
// <utc>: when the event's audio was heard, HH:MM:SSZ (monitor_utc.hpp; - when not known).
// seq: the frame's sequence number; - for DISCONNECT and its ACK (they carry the 0xFFFF sentinel).
// END: the session's copy (MonitorCopyTally) - frames decoded, DATA sequence numbers proven sent and
// not decoded, and its length in seconds. A station: its callsign, or 0x and the 6-hex-digit hash of
// one never heard in a CONNECT / CONNECT_ACK (as INCOMING writes it). The last field of END, MSG and
// FILE is the rest of the line (control characters become spaces). Never another station's raw
// bytes: a binary block is its size, a file its name and progress.

#include "gui/modem/monitor_station.hpp"

#include <cstdint>
#include <string>

namespace ultra::tnc {

// "" when the event has no line (a front-end-only event).
std::string formatMonitorLine(const gui::MonitorEvent& event);

// A MONITOR LOST line: the monitor's cumulative drops (events the TNC did not drain in time, audio
// it could not keep up with).
std::string formatMonitorLostLine(int64_t utc_ms, uint64_t events_dropped, uint64_t samples_dropped);

}  // namespace ultra::tnc
