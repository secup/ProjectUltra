#pragma once

// Finds dual chirps in received audio of any level, and reads the sender's CFO and the chirp's
// timing from the pair (docs/design/sync.md).

#include <span>
#include <vector>

#include "base/sample_time.hpp"
#include "sync/chirp.hpp"
#include "sync/chirp_correlator.hpp"
#include "sync/sweep_tracker.hpp"

namespace ultra::sync {

struct ChirpDetection {
    SampleTime start;       // the up sweep's first sample, the CFO's shift removed
    double start_fraction;  // and the fraction of a sample after it, 0..1
    double cfo_hz;          // the sender's signal arrives this far up
    double strength;        // the weaker sweep's S * TB
};

class ChirpDetector {
   public:
    // false_alarms_per_hour: how often noise alone may pass for one sweep, the threshold's only
    // input.
    ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour);

    // The next received audio; positions count the stream's samples from the first pushed.
    // Appends every dual chirp completed in it to `found`.
    void push(std::span<const float> audio, std::vector<ChirpDetection>& found);

    // The per-sweep threshold on S * TB: -ln(the per-trial false-alarm probability).
    double threshold() const { return threshold_; }

   private:
    void pair(const SweepPeak& down, std::vector<ChirpDetection>& found);

    ChirpGeometry geometry_;
    ChirpCorrelator correlator_;
    double threshold_;
    SampleTime cfo_window_;  // how far the CFO range moves one sweep's peak
    SweepTracker up_tracker_;
    SweepTracker down_tracker_;
    std::vector<SweepPeak> ups_;  // up sweeps waiting for their down sweep
};

}  // namespace ultra::sync
