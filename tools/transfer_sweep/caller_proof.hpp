#pragma once

// How the callee of a call came to know its caller, from both stations' records.

#include <cstddef>
#include <optional>

#include "transfer_sweep/study.hpp"

namespace ultra::sweep {

// When a frame the station heard started on the air: its sync start in the input stream, less
// the card's input latency, on the card's clock.
double heardAirS(const StationRun& station, const engine::StationEvent& event);

// The callee's proof of the caller in this call (its seq: a renewed call's proof can come ahead
// of the old call's Disconnected), on its clock: at or before the first file it takes where the
// stream carries the proof (`in_stream`), else at or before its first link key-down after
// `connected` (the key-down's report comes after it ends).
std::optional<SampleTime> identifiedInTime(const StationRun& callee, std::size_t connected,
                                           wire::StationHash caller, bool in_stream);

// Whether the callee knew the caller at `at` from a full Connect, which carries the callsign: it
// decoded, then, a frame that began while one of the caller's Connects was on the air (a sync
// start lies a few ms into its key-down). Of a scene's only two stations.
bool namedByConnect(const StationRun& caller, const StationRun& callee, SampleTime at);

}  // namespace ultra::sweep
