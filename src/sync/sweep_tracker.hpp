#pragma once

// One sweep's arrivals in its statistic S * TB: the samples above the threshold, gathered into
// clusters (one arrival, all its paths). Each is reported once it closes, timed on its earliest
// path, so both sweeps of a dual chirp time the same path whichever is strongest
// (docs/design/sync.md, Multipath).

#include <optional>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::sync {

struct SweepPeak {
    SampleTime position;  // the earliest path's sweep start
    double fraction;      // the parabola through it and its neighbours, -0.5..0.5 from it
    double strength;      // the strongest path's S * TB
};

// A path counts down to a tenth of the strongest's power: above the -13 dB sidelobes of a linear
// sweep's compressed pulse, so a sidelobe is never taken for an earlier path.
inline constexpr double kPathLevel = 0.1;

class SweepTracker {
   public:
    // max_spread: the longest delay spread one arrival may have. A cluster closes once the
    // statistic has stayed below the threshold that long, or once it has spanned twice that.
    SweepTracker(double threshold, SampleTime max_spread);

    // The statistic for the sweep starting at `position` (one call per position, in order).
    // Returns a cluster when it closes.
    std::optional<SweepPeak> step(SampleTime position, double strength);

   private:
    SweepPeak close() const;

    double threshold_;
    SampleTime max_spread_;
    bool open_ = false;
    SampleTime opened_ = 0;
    SampleTime last_above_ = 0;
    std::vector<SweepPeak> paths_;  // every local maximum above the threshold in the cluster
    double previous_ = 0.0;
    double previous2_ = 0.0;
};

}  // namespace ultra::sync
