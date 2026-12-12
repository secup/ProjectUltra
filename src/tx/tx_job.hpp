#pragma once

// One key-down, as the control thread asks for it (SPEC, Data that crosses modules): its frames,
// coded, and the earliest sample it may start. tx renders it to audio off the callback; audio
// plays it and reports when it went out (docs/design/engine.md).

#include <cstddef>
#include <cstdint>
#include <vector>

#include "base/rung.hpp"
#include "base/sample_time.hpp"

namespace ultra::tx {

// One frame's coded air bits, packed MSB-first as fec::Codec::encode writes them, a whole number
// of symbols of `modulation` (phy::robustAirBits).
struct TxFrame {
    Modulation modulation;
    std::vector<std::uint8_t> air;
    std::size_t air_bits;
};

struct TxJob {
    // The first sample the radio may key at, on the station's own clock: a reply waits for the
    // peer's announced release, a retry for its back-off. 0: as soon as the channel allows.
    SampleTime not_before = 0;
    std::vector<TxFrame> frames;  // sent back to back, each a robust frame (its own chirp)
};

// The job's audio at `peak` (the analytic envelope's largest value): every frame rendered by
// robustFrame, in order.
std::vector<float> renderJob(const TxJob& job, double peak);

}  // namespace ultra::tx
