#pragma once

// What an OFDM frame's decode says of its sender's CFO (docs/design/sync.md, CfoTracker).

#include <optional>

#include "rx/ofdm_frame_reader.hpp"
#include "sync/cfo_tracker.hpp"

namespace ultra::rx {

// The grid a decoded frame's CRC passed on and what its own LTS measured: a code tolerates some
// offset, so a CRC at a grid does not measure it (sync.md, CfoTracker). None without a reading, nor
// from a join: its earlier copies may have carried the CRC.
std::optional<sync::CfoReading> cfoReading(const OfdmDecision& decision);

// How far the sender may lie from the grid a frame was read at: what its own LTS certified, within
// the prior's bound (sync::boundAtGrid). Unknown for a join: the sum confirms the payload, not any
// copy's CFO.
double cfoSpanHz(const OfdmDecision& decision, const sync::CfoPrior& prior);

}  // namespace ultra::rx
