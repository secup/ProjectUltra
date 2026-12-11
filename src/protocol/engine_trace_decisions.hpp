#pragma once
// The rate and waveform decisions an engine trace holds, one readable line each (L7 slice 1,
// docs/L7_RATE_CONTROL_DESIGN.md §4). A replayed fixture reproduces its recording record for record
// (engine_trace_replay.hpp), so the recording's decisions are the decisions today's engine makes on
// its inputs; tests/data/l7_decisions/ pins them, and a changed decision shows up as the first line
// that moved, with its time and group, instead of as an opaque record divergence.
//
// A decision line: "<t_ms> <what> <fields>". Kinds:
//   ack       a tone ACK this station sent: group, type, the 5-bit command word and what it names
//             (an OFDM rung, an MC-DPSK rung, none), the startup-probe flag, the drive advisory
//   mode      the data mode this station committed (OutDataModeChanged)
//   cross     a waveform crossing (OutWaveformCrossing)
//   prior     the receiver's rung prior for a lost descriptor (OutRxRungPrior)
//   advise    a drive advisory the peer sent this station (OutDriveAdvisory)
//   negotiate / connect-waveform   the connect-time waveform
// The frame mask is not a rate decision and is left out: the L5 receiver rebuild moves it.

#include "protocol/engine_trace.hpp"

#include <string>
#include <vector>

namespace ultra {
namespace protocol {
namespace trace {

// The 5-bit session rung word an ACK carries, named: "ofdm:<MOD> <RATE>", "mcdpsk:<MOD>", "none",
// or "word<N>" for a value no rung uses.
std::string describeRungWord(uint8_t word);

std::vector<std::string> extractDecisions(const std::vector<Record>& records);

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
