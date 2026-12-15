#pragma once

// Each frame's outcome as one CSV line, appended to a file across runs, so that two runs' arms
// can be paired frame by frame (tools/ofdm_fer/paired_outcomes.py): every input that makes a
// frame (rung, geometry, channel, IF filter, dial, pilot spacing, the window's advance as read
// and the lock error, prior, TX, SNR, seed) is a column, and each run's lines carry a run id. A
// file holding another header is refused, never mixed. ofdm_fer and robust_fer write it.

#include <cstdint>
#include <fstream>
#include <span>
#include <string>

namespace ultra::sweep {

inline constexpr const char* kOutcomesHeader =
    "run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,noise,tx,"
    "snr_db,seed,decoded,residual_read";

// A frame's outcome bits.
inline constexpr std::uint8_t kFrameDecoded = 1;
inline constexpr std::uint8_t kFrameResidualRead = 2;

// One point's columns before its frames: every input but the seed, as the row prints them.
struct OutcomePoint {
    unsigned rung;
    const char* geometry;
    const std::string& channel;
    const std::string& if_filter;
    const std::string& dial_hz;
    std::size_t pilot_spacing;
    const std::string& advance;     // the advance the grid read with, never "none"
    const std::string& lock_error;  // 0 when none was given
    const char* prior;
    const char* noise;
    const std::string& tx;  // the arm
    const std::string& snr_db;
};

// `path` opened to append, `header` written to an empty file: whether that failed (a file holding
// another header is refused, never mixed).
bool openAppend(const std::string& path, const char* header, std::ofstream& file);

class OutcomeFile {
   public:
    // Opens `path` to append (nothing if empty), writing the header to an empty file.
    explicit OutcomeFile(const std::string& path);

    // Nothing was asked, or the file is open, holds this header and every write so far succeeded.
    bool ok() const { return !failed_; }
    // This run's id: the start time in nanoseconds, in hex (a run's other files carry it too).
    const std::string& run() const { return run_; }

    // One line a frame: frame f is seed first_seed + f, its bits kFrameDecoded |
    // kFrameResidualRead.
    void write(const OutcomePoint& point, std::span<const std::uint8_t> frames,
               std::uint64_t first_seed);

    // Flushes and closes; ok() afterwards says whether everything reached the file.
    void close();

   private:
    std::ofstream file_;
    bool failed_ = false;
    std::string run_;
};

}  // namespace ultra::sweep
