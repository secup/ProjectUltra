#pragma once

// A point's frames through FrameRunner on worker threads (docs/design/tools.md): frame f runs on
// seed + f, whatever the number of threads, and the totals are summed in frame order, so a point's
// row is the same for any --jobs.

#include <cstdint>
#include <optional>
#include <vector>

#include "robust_fer/frame.hpp"

namespace ultra::robustfer {

struct Point {
    std::uint64_t frames = 0;
    std::uint64_t decoded = 0;
    std::uint64_t wrong_accepts = 0;  // blocks the wire accepted other than the frames sent
    std::uint64_t found = 0;          // frames with an event at their chirp
    std::uint64_t iterations = 0;     // summed over every frame (0 for a frame with no event)
    // The found frames' channel SNR readings, their mean as a power ratio in dB: on fading a frame
    // reads its own fade, and the mean power is what the path's SNR states (connect_sweep's test).
    double snr_read_db = 0.0;
    // The receiver's wall time per frame (FrameResult): its mean, and the longest push's mean, 99th
    // percentile (nearest rank) and maximum over the frames, in ms.
    double rx_ms = 0.0;
    double push_ms = 0.0;
    double push_p99_ms = 0.0;
    double push_max_ms = 0.0;
    // Frame f's (seed + f) outcome bits (sweep::kFrameDecoded) and reading: what --outcomes
    // writes.
    std::vector<std::uint8_t> frame_bits;
    std::vector<std::optional<sweep::FrameReading>> readings;
    // Frame f's frame before decoded (FrameResult::heard_previous; --prior previous).
    std::vector<std::uint8_t> heard_previous;
};

// The point's totals over `frames` frames on `jobs` threads; a frame that throws stops the others
// and is rethrown once every thread has joined.
Point measure(const FrameSetup& setup, std::uint64_t frames, std::uint64_t seed,
              std::uint64_t jobs);

}  // namespace ultra::robustfer
