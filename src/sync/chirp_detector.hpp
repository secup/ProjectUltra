#pragma once

// Finds dual chirps in received audio of any level, and reads the sender's CFO and the chirp's
// timing from the pair (docs/design/sync.md).

#include <cstdint>
#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

struct ChirpDetection {
    SampleTime start;       // the first sweep's first sample, the CFO's shift removed
    double start_fraction;  // and the fraction of a sample after it, 0..1
    double cfo_hz;          // the sender's signal arrives this far up
    double strength;        // the weaker sweep's S * TB
    ChirpOrder order;       // which sweep came first
};

class ChirpDetector {
   public:
    // false_alarms_per_hour: how often noise alone may pass for one sweep, the threshold's only
    // input.
    ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour);

    // The next received audio; positions count the stream's samples from the first pushed.
    // Appends every dual chirp completed in it to `found`.
    void push(std::span<const float> audio, std::vector<ChirpDetection>& found);

    // The stream has ended: no sweep can compete any more, so every pair waiting is decided.
    void finish(std::vector<ChirpDetection>& found);

    // The per-sweep threshold on S * TB: -ln(the per-trial false-alarm probability).
    double threshold() const { return threshold_; }

    // The most input samples between a chirp's start and the push that reports it: its second
    // sweep one spacing on, that sweep's own partner window after it (pairs are decided once
    // every competing pair is known), the trackers' closing and the correlator's lag.
    SampleTime reportLag() const;

   private:
    // A sweep that may begin a pair: an up sweep an UpDown chirp, a down sweep a DownUp one.
    struct Sweep {
        SweepPeak peak;
        ChirpOrder begins;
        std::uint64_t id;
    };
    // Two sweeps that could be one chirp, and when no sweep that competes for either can still
    // come: the second's own partner would have closed by then.
    struct Pairing {
        ChirpDetection detection;
        std::uint64_t first;
        std::uint64_t second;
        SampleTime due;
    };

    void sweep(const SweepPeak& peak, ChirpOrder begins);
    void decide(SampleTime now, std::vector<ChirpDetection>& found);
    bool takenAmongKnown(const Pairing& pairing) const;
    static bool shares(const Pairing& a, const Pairing& b) {
        return a.first == b.first || a.first == b.second || a.second == b.first ||
               a.second == b.second;
    }
    ChirpDetection detection(const SweepPeak& first, const SweepPeak& second,
                             ChirpOrder order) const;

    ChirpGeometry geometry_;
    ChirpCorrelator correlator_;
    double threshold_;
    SampleTime max_spread_;  // one arrival's longest delay spread
    SampleTime window_;      // how far the pair's spacing may move: CFO range, a path, the clocks
    SweepTracker up_tracker_;
    SweepTracker down_tracker_;
    std::vector<Sweep> sweeps_;     // recent sweeps not in a chirp, each a possible first
    std::vector<Pairing> pending_;  // pairs not decided yet
    std::uint64_t next_id_ = 0;
};

}  // namespace ultra::sync
