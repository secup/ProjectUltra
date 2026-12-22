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

// Only the caller's actual setup determines whether DATA starts with a callsign: after a short
// exchange or a first burst, or a full Connect that follows one. The file item itself is the same
// even on a failed setup.
enum class DataSetup : std::uint8_t { Failed, Full, Short };

struct StreamLayout {
    std::size_t item_bytes;  // includes the file header
    std::size_t header_bytes;
    DataSetup setup = DataSetup::Full;

    std::size_t callsignBytes() const;
    std::size_t bytes() const;  // complete stream, before any saturation of the setup hint
    bool valid() const;
};

// Reproduce the sender's deterministic encoding offline, even if no DATA reached the peer.
StreamLayout encodedLayout(std::span<const std::uint8_t> file, DataSetup setup);

struct FileRange {
    std::size_t begin;
    std::size_t end;

    bool operator==(const FileRange&) const = default;
};

// ACKs name stream bytes, including the callsign and file header. A re-cut can overlap
// previously acknowledged bytes and can fill several gaps in one event.
class FileCoverage {
   public:
    explicit FileCoverage(StreamLayout stream);

    // Newly covered half-open encoded body intervals in increasing order. Empty for a
    // duplicate or overhead only. No result if the stream range is invalid.
    std::optional<std::vector<FileRange>> acknowledge(std::size_t offset, std::size_t length);
    // Unlike the file totals, claims must account for the stream header too.
    bool holds(std::size_t offset, std::size_t length) const;
    std::size_t covered() const { return covered_; }

   private:
    bool valid(std::size_t offset, std::size_t length) const;
    std::vector<bool> seen_;
    std::size_t body_start_;
    std::size_t covered_ = 0;
};

struct Ceilings {
    double occupied_hz;
    double shannon_bps;
    std::optional<double> raw_bps;  // the first rung's; none when the answerer picks it
};

// Shannon over the channel's occupied band and the raw rate of its first rung.
// Wideband also admits robust starts. With kNoRung the answerer picks and raw_bps is empty.
std::optional<Ceilings> ceilings(const phy::OfdmGeometry& geometry, RungCode code, double snr_db);

struct CallSample {
    double elapsed_s;
    std::optional<double> connect_s;
    std::size_t delivered_bytes;  // whole file verified at B and acknowledged at A, zero otherwise
    // The transfer's start to the sender's FileSent (goodputBps's span): the file's transfer with
    // every resend and turnaround in it, never the connect or the close. connect_s ends at that
    // start.
    // Exactly the delivered calls have one.
    std::optional<double> transfer_s;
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
    // The delivered calls' file bits over their transfer spans, pooled: none without a delivery.
    std::optional<double> transfer_bps;
    std::size_t failures;
    double failed_s;
};

std::optional<CallSummary> summarize(std::span<const CallSample> calls);

}  // namespace ultra::sweep
