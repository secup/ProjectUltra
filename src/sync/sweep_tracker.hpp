#pragma once

// One sweep's arrivals in its statistic S * TB: the samples above the threshold, gathered into
// clusters (one arrival, all its paths). Each is reported once it closes, timed on its earliest
// path, so both sweeps of a dual chirp time the same path whichever is strongest
// (docs/design/sync.md, Multipath).

#include <cstddef>
#include <cstdint>
#include <optional>
#include <vector>

#include "base/sample_time.hpp"

namespace ultra::sync {

struct SweepPeak {
    SampleTime position;  // the earliest path's sweep start
    double fraction;      // the parabola through it and its neighbours, -0.5..0.5 from it
    double strength;      // the strongest path's S * TB
    // Clusters with less than one spread of quiet between them are pieces of one arrival: the bound
    // on a cluster's span cut it.
    std::int64_t arrival = 0;
};

// A path counts down to a tenth of the strongest's power: above the -13 dB sidelobes of a linear
// sweep's compressed pulse, so a sidelobe is never taken for an earlier path.
inline constexpr double kPathLevel = 0.1;
// The compressed pulse's highest sidelobe, as a power ratio to its peak: -13.3 dB for a linear
// sweep of flat envelope (sin(x) / x), lower with the ramps (tests/sync, both geometries).
inline constexpr double kSidelobeLevel = 0.05;
// The chance a sidelobe plus the noise passes for an earlier path, per local maximum. The noise is
// complex Gaussian of unit power on the statistic's scale (S * TB, mean 1 in noise alone), so it
// adds more than z to the sidelobe's amplitude with probability exp(-z^2).
inline constexpr double kFalsePathProbability = 1e-4;

// The power an earlier path needs, for a strongest path of `strongest`: a tenth of it, and more
// than its own sidelobe plus the noise could reach, (sqrt(kSidelobeLevel strongest) + z)^2. At high
// SNR the tenth binds; below about 5 dB the noise term does (docs/design/sync.md, Multipath). The
// strongest itself always qualifies.
double pathLevel(double strongest);

class SweepTracker {
   public:
    // max_spread: the longest delay spread one arrival may have. A cluster closes once the
    // statistic has stayed below the threshold that long, once it has spanned twice that from
    // its earliest path, or three times that from its first sample.
    SweepTracker(double threshold, SampleTime max_spread);

    // The statistic for the sweep starting at `position` (one call per position, in order).
    // Returns a cluster when it closes, unless it held no local maximum: the falling skirt of the
    // cluster before it, or the rise of the next.
    std::optional<SweepPeak> step(SampleTime position, double strength);

   private:
    void addPath(SampleTime position, double next);
    SampleTime spanStart() const;
    bool spent(SampleTime position) const;
    std::optional<SweepPeak> close() const;

    double threshold_;
    SampleTime max_spread_;
    bool open_ = false;
    SampleTime opened_ = 0;
    SampleTime last_above_ = 0;
    std::int64_t arrival_ = 0;
    std::vector<SweepPeak> paths_;  // every local maximum above the threshold in the cluster
    double strongest_ = 0.0;        // the strongest of them
    std::size_t earliest_ = 0;      // the earliest at the strongest's path level
    double previous_ = 0.0;
    double previous2_ = 0.0;
};

}  // namespace ultra::sync
