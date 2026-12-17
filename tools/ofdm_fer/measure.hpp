#pragma once

// A point's frames through FrameRunner on worker threads (docs/design/tools.md): frame f runs on
// seed + f, whatever the number of threads, so a point's totals are the same for any --jobs.

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "ofdm_fer/frame.hpp"
#include "sweep_common/outcomes.hpp"

namespace ultra::ofdmfer {

struct Point {
    std::uint64_t decoded = 0;
    std::uint64_t iterations = 0;
    std::uint64_t residual_read = 0;  // --noise residual: frames the residuals read
    std::uint64_t partial = 0;        // of those, frames with a carrier they did not cover
    double rise_db = 0.0;             // the residual reading's rise over the LTS's, summed
    double es_n0_db = 0.0;  // with tx: the delivered coherent Es/N0's mean over the frames
    double evm_db = 0.0;    // with tx: the data cells' distortion, its mean
    std::vector<std::uint8_t> frames;  // frame f (seed + f): kFrameDecoded | kFrameResidualRead
    // --estimate truth: each data symbol's estimate error (FrameResult::symbol_error), summed
    // over the `profiled` frames that read one.
    std::vector<double> symbol_error;
    std::uint64_t profiled = 0;
    // resoft: each frame's FrameResult::reliability (none: never reached the decoder); empty
    // when no frame had one.
    std::vector<std::optional<FrameReliability>> reliability;
    // Each frame's reading (FrameResult's), none for a frame never read; empty when no frame was.
    std::vector<std::optional<sweep::FrameReading>> readings;
};

using sweep::kFrameDecoded;  // a frame's outcome bits (sweep_common/outcomes.hpp)
using sweep::kFrameResidualRead;

// The point's totals over `frames` frames on `jobs` threads; a frame that throws stops the others
// and is rethrown once every thread has joined.
Point measure(const FrameSetup& setup, std::uint64_t frames, std::uint64_t seed,
              std::uint64_t jobs);

// The shortest text that reads back as the same double: a row's inputs given back exactly.
std::string exact(double value);

}  // namespace ultra::ofdmfer
