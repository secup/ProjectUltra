#pragma once

// The probe's report: every frame the receiver found, then per shape what arrived of what was
// sent, with the channel SNR and CFO each frame read.

#include <cstddef>
#include <optional>
#include <ostream>
#include <vector>

#include "frame_probe/plan.hpp"
#include "rx/rx_event.hpp"

namespace ultra::probe {

// What the channel really was, when the probe knows (a simulation, or a channel simulator's
// dial): the report prints each reading's error against it.
struct Truth {
    std::optional<double> snr_db;
    std::optional<double> dial_offset_hz;
};

// Returns how many planned frames did not decode.
std::size_t printReport(std::ostream& out, const std::vector<PlannedFrame>& plan,
                        const std::vector<rx::RxEvent>& events, const Truth& truth);

}  // namespace ultra::probe
