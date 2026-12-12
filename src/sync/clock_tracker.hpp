#pragma once

// The session's drift model: the sender's sample clock against the receiver's
// (docs/design/sync.md, Sound-card drift). Two sound cards never share a clock: 20-50 ppm apart
// is common, cheap USB cards reach 100-200. A burst is synchronized once, by its chirp, and its
// members are read at the stride times this ratio, never re-timed on their own (SPEC: per-member
// re-slicing lost about 50 % of bursts on fading).
//
// Each burst's decoded members, timed in rx, lie on a line: offset = c + s * nominal, s the
// clocks' rate difference. One burst's line is not trusted: on a multipath channel the paths' mean
// delay wanders within a burst and looks like a slope, but that trend changes from burst to burst
// while a clock offset does not. So the session's slope is the mean over recent bursts, applied
// only once it is significant against their spread.

#include <cstddef>
#include <deque>
#include <span>

namespace ultra::sync {

// One decoded member: `nominal` sender samples after its burst's chirp end, heard `offset`
// receiver samples later than that (its measured place less `nominal`).
struct ClockPoint {
    double nominal = 0.0;
    double offset = 0.0;
};

class ClockTracker {
   public:
    // No pair of sound cards is 500 ppm apart: a burst's line steeper than that is a misreading.
    static constexpr double kMaxPlausibleSlope = 500e-6;
    // The recent bursts the session's slope averages: a few minutes of a session, over which a
    // crystal's temperature drift (well under 1 ppm a minute) stays under the slope's spread.
    static constexpr std::size_t kWindowBursts = 8;

    // One burst's timed members; fewer than two give no line and change nothing.
    void addBurst(std::span<const ClockPoint> members);

    // Receiver samples per sender sample: 1 + slope() once it is significant, else exactly 1.
    double ratio() const;
    // The mean of the recent bursts' slopes, samples per sample (ppm * 1e-6); 0 with none.
    double slope() const;
    // Its standard error over the bursts (their spread over the root of their count); infinite
    // below two bursts.
    double standardError() const;
    // The slope differs from 0 beyond Student's t at the bursts' degrees of freedom for a
    // two-sided 0.27 % (a 3-sigma normal tail): a 0-ppm link is corrected on about one decision
    // in 370 by its spread alone, and then by about its standard error.
    bool significant() const;
    std::size_t bursts() const { return slopes_.size(); }

   private:
    std::deque<double> slopes_;
};

}  // namespace ultra::sync
