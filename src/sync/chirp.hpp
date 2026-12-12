#pragma once

// The dual chirp every robust frame and every burst anchor starts with: an up sweep, a gap, a down
// sweep, a gap. The pair separates the CFO from the timing (docs/design/sync.md).

#include <cstddef>
#include <span>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::sync {

struct ChirpGeometry {
    double low_hz;
    double high_hz;
    double sweep_s;  // each way
    double gap_s;    // after each sweep
    double ramp_s;   // raised-cosine ramp at each end of a sweep
};

// Inside every SSB passband the modem is specified for: 1.2 s in all.
inline constexpr ChirpGeometry kWideChirp{
    .low_hz = 300.0, .high_hz = 2700.0, .sweep_s = 0.5, .gap_s = 0.1, .ramp_s = 0.01};
// The centre of a 500 Hz IF filter.
inline constexpr ChirpGeometry kNarrowChirp{
    .low_hz = 1250.0, .high_hz = 1750.0, .sweep_s = 1.0, .gap_s = 0.1, .ramp_s = 0.01};

// [up][gap][down][gap] at a constant envelope of `amplitude` between the ramps.
std::vector<float> dualChirp(const ChirpGeometry& geometry, double amplitude);

struct ChirpDetection {
    SampleTime start;       // the up sweep's first sample, the CFO's shift removed
    double start_fraction;  // and the fraction of a sample after it, 0..1
    double cfo_hz;          // the sender's signal arrives this far up
    double phantom_hz;      // the CFO error multipath can cause: delay spread k / 2 at most
    double strength;        // the weaker sweep's S * TB; exponential with mean 1 on noise alone
};

class ChirpDetector {
   public:
    // false_alarms_per_hour: how often noise alone may pass for one sweep (the threshold's only
    // input; docs/design/sync.md).
    ChirpDetector(const ChirpGeometry& geometry, double false_alarms_per_hour);

    // The next received audio, of any level, whose first sample is `first`. Appends every dual
    // chirp completed in it to `found`.
    void push(std::span<const float> audio, SampleTime first, std::vector<ChirpDetection>& found);

    // The per-sweep threshold on S * TB.
    double threshold() const { return threshold_; }

   private:
    ChirpGeometry geometry_;
    double threshold_;
};

}  // namespace ultra::sync
