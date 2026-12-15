#pragma once

// Finds dual chirps in received audio of any level, and reads the sender's CFO and the chirp's
// timing from the pair (docs/design/sync.md).

#include <array>
#include <cstddef>
#include <memory>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/chirp_noise.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

// The false chirps stationary noise may make per hour, per geometry: a tenth of the measured
// bound (none in 30 hours: 0.1 an hour, sync.md), so that a 30-hour run can confirm it.
inline constexpr double kFalseChirpsPerHour = 0.01;

struct ChirpDetection {
    SampleTime start;       // the first sweep's first sample, the CFO's shift removed
    double start_fraction;  // and the fraction of a sample after it, 0..1
    double cfo_hz;          // the sender's signal arrives this far up
    double strength;        // the weaker sweep's S * TB
    ChirpOrder order;       // which sweep came first
};

// First sweep's start on the receiver clock, corrected for sample-rate error.
// The uncorrected detection remains the coordinate for the chirp level meter.
double chirpStartAtRatio(const ChirpDetection& detection, const ChirpGeometry& geometry,
                         double ratio);

// A winning pair's complex outputs on the two integer peak grids. Use the
// original peak positions, including for a half-sample tie in the interpolation.
inline constexpr SampleTime kChirpMargin = 240;  // 5 ms at 48 kHz
using ChirpLags = std::array<dsp::Complex, 2 * kChirpMargin + 1>;

struct ChirpEvidence {
    ChirpDetection detection;
    SampleTime up_position;
    SampleTime down_position;
    ChirpLags up;
    ChirpLags down;
};

// How far a pair's second sweep may lie from one spacing after its first, both ways together, in
// seconds: the window the noise law prices (chirp_noise.hpp).
double pairWindowSeconds(const ChirpGeometry& geometry);

class ChirpDetector {
   public:
    // false_chirps_per_hour: the false chirps noise alone may make (kFalseChirpsPerHour in a
    // station); it sets the pair's threshold (docs/design/sync.md, Fading: the two sweeps'
    // evidence).
    ChirpDetector(const ChirpGeometry& geometry, double false_chirps_per_hour);

    // Optional OFDM evidence. The caller's slots must outlive the detector.
    // Consume the filled prefix before clearing it on the same thread.
    // No slots means no history. A full buffer or incomplete lags drop the
    // evidence only. The next clear releases the slots and resets the count.
    ChirpDetector(const ChirpGeometry& geometry, double false_chirps_per_hour,
                  std::span<ChirpEvidence> slots);
    // Thresholds given outright: a noise-law test at levels where false chirps are countable.
    ChirpDetector(const ChirpGeometry& geometry, const ChirpThresholds& thresholds,
                  std::span<ChirpEvidence> slots = {});
    std::span<const ChirpEvidence> captured() const { return slots_.first(filled_); }
    std::size_t droppedCaptures() const { return dropped_; }
    void clearCapture() { filled_ = dropped_ = 0; }

    // The next received audio; positions count the stream's samples from the first pushed.
    // Appends every dual chirp completed in it to `found`.
    void push(std::span<const float> audio, std::vector<ChirpDetection>& found);

    // The stream has ended: no sweep can compete any more, so every pair waiting is decided.
    void finish(std::vector<ChirpDetection>& found);

    // The S * TB each sweep must reach: noise anywhere in the pair window reaches it with
    // kPartnerNoiseProbability.
    double threshold() const { return thresholds_.sweep; }
    // The S * TB the two sweeps must reach together: noise makes false_chirps_per_hour.
    double pairThreshold() const { return thresholds_.pair; }

    // The most input samples between a chirp's start and the push that reports it: its second
    // sweep one spacing on, that sweep's own partner window after it (pairs are decided once
    // every competing pair is known), the trackers' closing and the correlator's lag.
    SampleTime reportLag() const;

   private:
    // A sweep that may begin a pair: an up sweep an UpDown chirp, a down sweep a DownUp one.
    struct Sweep {
        SweepPeak peak;
        ChirpOrder begins;
    };
    // Two sweeps that could be one chirp, and when no sweep that competes for either can still
    // come: the second's own partner would have closed by then.
    struct Pairing {
        ChirpDetection detection;
        double evidence;  // both sweeps' S * TB: what noise would have to reach
        SampleTime due;
        SampleTime up_position;
        SampleTime down_position;
    };

    ChirpStatistic record(float sample);
    void capture(const Pairing& pair);
    bool copyLags(SampleTime peak, dsp::Complex ChirpCorrelations::* direction,
                  ChirpLags& lags) const;

    void sweep(const SweepPeak& peak, ChirpOrder begins);
    void decide(SampleTime now, std::vector<ChirpDetection>& found);
    bool takenAmongKnown(const Pairing& pairing) const;
    static bool shares(const Pairing& a, const Pairing& b) {
        // One tracker emits disjoint clusters. Its peak position uniquely identifies
        // that sweep, even if the opposite tracker peaks at the same position.
        return a.up_position == b.up_position || a.down_position == b.down_position;
    }
    ChirpDetection detection(const SweepPeak& first, const SweepPeak& second,
                             ChirpOrder order) const;

    ChirpGeometry geometry_;
    ChirpCorrelator correlator_;
    SampleTime max_spread_;  // one arrival's longest delay spread
    SampleTime window_;      // how far the pair's spacing may move: CFO range, a path, the clocks
    ChirpThresholds thresholds_;
    SweepTracker up_tracker_;
    SweepTracker down_tracker_;
    std::vector<Sweep> sweeps_;     // recent sweeps not in a chirp, each a possible first
    std::vector<Pairing> pending_;  // pairs not decided yet
    std::span<ChirpEvidence> slots_;
    std::size_t filled_ = 0;
    std::size_t dropped_ = 0;
    std::unique_ptr<ChirpCorrelations[]> history_;
    std::size_t capacity_ = 0;
    std::size_t head_ = 0;     // next write
    SampleTime recorded_ = 0;  // number of matched outputs since construction
};

}  // namespace ultra::sync
