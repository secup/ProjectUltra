#pragma once

// Whole calls, including time spent on incomplete transfers. All accounting
// runs on the recorded events after each station has left its audio path.

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

#include "base/rung.hpp"
#include "phy/ofdm.hpp"

namespace ultra::sweep {

struct FileRange {
    std::size_t begin;
    std::size_t end;

    bool operator==(const FileRange&) const = default;
};

// ACKs name stream bytes, including the file header. A re-cut can overlap
// previously acknowledged bytes and can fill several gaps in one event.
class FileCoverage {
   public:
    explicit FileCoverage(std::size_t file_bytes);

    // Newly covered half-open file intervals in increasing order. Empty for a
    // duplicate or header only. No result if the stream range is invalid.
    std::optional<std::vector<FileRange>> acknowledge(std::size_t offset, std::size_t length);
    std::size_t covered() const { return covered_; }

   private:
    std::vector<bool> seen_;
    std::size_t covered_ = 0;
};

struct Ceilings {
    double occupied_hz;
    double shannon_bps;
    double raw_bps;
};

std::optional<Ceilings> ceilings(const phy::OfdmGeometry& geometry, RungCode code, double snr_db);

// A file can be complete and byte-exact at B even when A never hears its ACK.
enum class FileVerdict : std::uint8_t { None, Exact, Corrupt };

struct TransferResult;
// No verdict if the file queue disagrees with the station, or B accepted wrong bytes.
std::optional<FileVerdict> fileVerdict(const TransferResult& run);

struct CallSample {
    double elapsed_s;
    std::optional<double> connect_s;
    std::size_t delivered_bytes;  // whole file verified at B and acknowledged at A, zero otherwise
    FileVerdict file_verdict = FileVerdict::None;
};

struct RateEstimate {
    double bps;
    double lower_bps;
    double upper_bps;
};

struct CallSummary {
    RateEstimate per_seed;
    RateEstimate per_airtime;
    std::optional<double> mean_connect_s;
    std::size_t failures;
    std::size_t corrupt_files;
    double failed_s;
};

std::optional<CallSummary> summarize(std::span<const CallSample> calls);

}  // namespace ultra::sweep
