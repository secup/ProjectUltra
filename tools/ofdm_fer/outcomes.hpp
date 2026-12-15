#pragma once

// Each frame's outcome as one CSV line, appended to a file across runs, so that two runs' arms
// can be paired frame by frame (tools/ofdm_fer/paired_outcomes.py): every input that makes a
// frame (rung, geometry, channel, IF filter, dial, pilot spacing, the window's advance as read
// and the lock error, prior, TX, SNR, seed) is a column, and each run's lines carry a run id. A
// file holding another header is refused, never mixed.

#include <cstdint>
#include <fstream>
#include <optional>
#include <span>
#include <string>

#include "ofdm_fer/frame.hpp"

namespace ultra::ofdmfer {

inline constexpr const char* kOutcomesHeader =
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,"
    "snr_db,seed,decoded,residual_read";

// --reliability: resoft's source attempt per frame (FrameReliability), its first 14 columns the
// frame's outcome line's; one line per nonempty |L| bin (bin_lo, kReliabilityEdges), or one with
// bin_lo empty and zero sums for a frame with no bin (a first read that decoded, was not
// re-read, or never reached the decoder: stop NoRead).
inline constexpr const char* kReliabilityHeader =
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,"
    "snr_db,seed,first_decoded,stop,attempted,bin_lo,count,wrong,expected_errors,logloss_sum";

// One point's columns before its frames: every input but the seed, as the row prints them.
struct OutcomePoint {
    unsigned rung;
    const char* geometry;
    const std::string& channel;
    const std::string& if_filter;
    const std::string& dial_hz;
    std::size_t pilot_spacing;
    const std::string& advance;     // the advance the grid read with (windowAdvance), never "none"
    const std::string& lock_error;  // 0 when none was given
    const char* prior;
    const char* noise;
    const std::string& tx;  // the arm: phy, or with --tx-clip plain and clipC
    const std::string& snr_db;
};

class Outcomes {
   public:
    // Opens `path` to append (nothing if empty), writing the header to an empty file; the same
    // for `reliability_path` with kReliabilityHeader.
    explicit Outcomes(const std::string& path, const std::string& reliability_path = {});
    ~Outcomes();
    Outcomes(const Outcomes&) = delete;
    Outcomes& operator=(const Outcomes&) = delete;

    // Nothing was asked, or the file is open, holds this header and every write so far succeeded.
    bool ok() const { return !failed_; }

    // One line a frame: frame f is seed first_seed + f, its bits kFrameDecoded |
    // kFrameResidualRead.
    void write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
               std::uint64_t first_seed);

    // resoft: `frames` frames' reliability lines (FrameReliability; a frame past the span's end
    // or without a value never reached the decoder), frame f seed first_seed + f.
    void writeReliability(const OutcomePoint& point,
                          std::span<const std::optional<FrameReliability>> reliability,
                          std::size_t frames, std::uint64_t first_seed);

    // Flushes and closes; ok() afterwards says whether everything reached the files.
    void close();

   private:
    std::ofstream file_;
    std::ofstream reliability_;
    bool failed_ = false;  // a file was asked for and could not be opened, or a write failed
    std::string run_;
};

}  // namespace ultra::ofdmfer
