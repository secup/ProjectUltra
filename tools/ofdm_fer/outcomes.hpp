#pragma once

// ofdm_fer's outcome files: each frame's outcome line (sweep_common/outcomes.hpp, shared with
// robust_fer) and, with --reliability, resoft's per-frame reliability lines, which carry the same
// run id and the outcome line's first 14 columns.

#include <cstdint>
#include <fstream>
#include <optional>
#include <span>
#include <string>

#include "ofdm_fer/frame.hpp"
#include "sweep_common/outcomes.hpp"

namespace ultra::ofdmfer {

// --reliability: resoft's source attempt per frame (FrameReliability), its first 14 columns the
// frame's outcome line's; one line per nonempty |L| bin (bin_lo, kReliabilityEdges), or one with
// bin_lo empty and zero sums for a frame with no bin (a first read that decoded, was not
// re-read, or never reached the decoder: stop NoRead).
inline constexpr const char* kReliabilityHeader =
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,"
    "snr_db,seed,first_decoded,stop,attempted,bin_lo,count,wrong,expected_errors,logloss_sum";

using sweep::OutcomePoint;

class Outcomes {
   public:
    // Opens `path` to append (nothing if empty), writing the header to an empty file; the same
    // for `reliability_path` with kReliabilityHeader.
    explicit Outcomes(const std::string& path, const std::string& reliability_path = {});
    ~Outcomes();
    Outcomes(const Outcomes&) = delete;
    Outcomes& operator=(const Outcomes&) = delete;

    // Nothing was asked, or the file is open, holds this header and every write so far succeeded.
    bool ok() const { return outcomes_.ok() && !failed_; }

    // One line a frame: frame f is seed first_seed + f, its bits kFrameDecoded |
    // kFrameResidualRead, its reading readings[f] (none past the span's end, or without a value).
    void write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
               std::uint64_t first_seed,
               std::span<const std::optional<sweep::FrameReading>> readings);

    // resoft: `frames` frames' reliability lines (FrameReliability; a frame past the span's end
    // or without a value never reached the decoder), frame f seed first_seed + f.
    void writeReliability(const OutcomePoint& point,
                          std::span<const std::optional<FrameReliability>> reliability,
                          std::size_t frames, std::uint64_t first_seed);

    // Flushes and closes; ok() afterwards says whether everything reached the files.
    void close();

   private:
    sweep::OutcomeFile outcomes_;
    std::ofstream reliability_;
    bool failed_ =
        false;  // the reliability file was asked for and could not be opened, or a write failed
};

}  // namespace ultra::ofdmfer
