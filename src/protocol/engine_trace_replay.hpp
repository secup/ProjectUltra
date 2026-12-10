#pragma once
// Re-drives a fresh ProtocolEngine from a recorded engine trace (N2, engine_trace.hpp) and checks
// that it produces the same trace: every input it re-records, every provider answer and every
// output, in the same order, at the same tick-clock time. Provider answers, the steady clock and the
// answers of the callbacks that return one come from the recording. Content outputs (what the peer's
// objects decoded to) are compared by kind only: the trace holds no content.
//
// A divergence is the first record where the replay and the recording differ. An input the trace
// lacks shows up as one, instead of as a stale fixture.
//
// Limit: a sender's DATA frames depend on what it sent (compression shrinks some payloads). The
// replay sends incompressible stand-ins of the recorded sizes, so a recording whose payload
// compressed diverges at its first DATA frame. A receiver's trace holds no such dependency.

#include "protocol/engine_trace.hpp"

#include <cstddef>
#include <string>
#include <vector>

namespace ultra {
namespace protocol {
namespace trace {

struct ReplayResult {
    bool ok = false;
    size_t records = 0;          // records in the recording
    size_t matched = 0;          // records the replay reproduced
    size_t outputs = 0;          // of them, outputs (content outputs included)
    bool environment_differs = false;  // the recording ran under other switches than this process
    std::string divergence;      // the first difference (empty when ok)
};

ReplayResult replayTrace(const std::vector<Record>& records);

// Sets this process's environment switches to the recording's (its Environment record; switches of
// EnvClass::Path are neither recorded nor touched) and returns them as recorded. Call it before any
// engine reads a switch - some policies read theirs once - so one recording per process.
std::string applyRecordedEnvironment(const std::vector<Record>& records);

}  // namespace trace
}  // namespace protocol
}  // namespace ultra
