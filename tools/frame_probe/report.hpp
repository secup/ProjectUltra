#pragma once

// The probe's report: every frame the receiver found, then per shape what arrived of what was
// sent, with the channel SNR and CFO each frame read.

#include <cstddef>
#include <optional>
#include <ostream>
#include <vector>

#include "frame_probe/plan.hpp"
#include "rx/rx_event.hpp"
#include "sync/chirp.hpp"

namespace ultra::probe {

// What the channel really was, when the probe knows (a simulation, or a channel simulator's
// dial): the report prints each reading's error against it.
struct Truth {
    std::optional<double> snr_db;
    std::optional<double> dial_offset_hz;
};

// Where the plan's frames lie, to match a chirp found (decoded or not) to the frame sent: each
// frame's chirp in the played audio (`copies` in a row per planned frame), and where a played
// sample k lands in the recording, clock_ratio * k + offset_samples, when the probe knows (a
// simulation's truth). Otherwise use decoded anchors and the detector's timing precision.
struct PlayedTimes {
    std::vector<std::size_t> frame_starts;
    std::size_t copies = 1;
    std::optional<double> clock_ratio;
    std::optional<double> offset_samples;
    sync::ChirpGeometry chirp = sync::kWideChirp;
};

// Returns how many planned frames did not decode.
std::size_t printReport(std::ostream& out, const std::vector<PlannedFrame>& plan,
                        const std::vector<rx::RxEvent>& events, const Truth& truth,
                        const PlayedTimes& played);

}  // namespace ultra::probe
