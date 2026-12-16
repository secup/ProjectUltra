#pragma once

// The session's drift model: the sender's sample clock against the receiver's
// (docs/design/sync.md, Sound-card drift). Two sound cards never share a clock: 20-50 ppm apart
// is common, cheap USB cards reach 100-200. A burst is synchronized once, by its chirp, and its
// members are read at the stride times this ratio, never re-timed on their own (SPEC: per-member
// re-slicing lost about 50 % of bursts on fading).
//
// Each burst's decoded members, timed in rx, lie on a line: offset = c + s * nominal, s the
// clocks' rate difference. Neither one burst nor a few agreeing bursts are trusted on their own:
// a multipath path switch moves one member (a late last member is a slope to a 3-point line, and
// two bursts misread alike agree exactly), and the paths' mean delay wanders within a burst like a
// slope. So each burst's line keeps its residual (how far its members are off it: a switched path
// is off a line drift would draw), the residuals pooled over recent bursts give the members'
// timing noise, and the slope is applied only once it stands out of both that noise and the
// bursts' spread. The error model is zero-mean noise per member, independent across bursts.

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
    // A member's timing is never trusted beyond its precision at the robust floors: rms 0.30
    // samples (16-FSK at -10 dB AWGN; docs/design/rx.md, Drift). A line through members that fit
    // it exactly claims no more.
    static constexpr double kTimingFloorSamples = 0.3;
    // Residual degrees of freedom before the members' noise counts as measured: two bursts of
    // three members. Bursts of two have none, and one burst cannot tell a switched path from drift.
    static constexpr std::size_t kMinResidualDof = 2;

    // One burst's timed members; fewer than two (or all at one place) give no line.
    void addBurst(std::span<const ClockPoint> members);

    // Receiver samples per sender sample: 1 + slope() once it is significant, else exactly 1.
    double ratio() const;
    // How far the clocks' true ratio may lie from ratio(): the slope's interval (below) about its
    // mean, from ratio() wherever ratio() stands, and never past the plausible pair
    // (kMaxPlausibleSlope, all of it while the interval is infinite). What a read that searches the
    // drift searches.
    double ratioSpan() const;
    // The mean of the recent bursts' slopes, samples per sample (ppm * 1e-6); 0 with none.
    double slope() const;
    // Its standard error: the larger of the bursts' spread and the pooled residual noise carried
    // through each burst's line, over the root of their count. Infinite below two bursts or
    // kMinResidualDof.
    double standardError() const;
    // The slope differs from 0 beyond Student's t for a two-sided 0.27 % (a 3-sigma normal tail)
    // at the fewer of the bursts' and the residuals' degrees of freedom.
    bool significant() const;
    std::size_t bursts() const { return lines_.size(); }

   private:
    // The slope's two-sided 0.27 % half-width: Student's t at the fewer of the bursts' and the
    // residuals' degrees of freedom times standardError(); infinite with it.
    double interval() const;
    struct Line {
        double slope;
        double sxx;  // the members' spread in nominal: sum (x - mean x)^2
        double rss;  // the members' squared distances from the line
        std::size_t dof;
    };
    std::size_t residualDof() const;
    std::deque<Line> lines_;
};

}  // namespace ultra::sync
