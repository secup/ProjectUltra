#pragma once

// Where a burst's frames lie while the call's clock is unmeasured (docs/design/sync.md, Drift
// inside a burst): the frames' own first arrivals, each heard before its frame is read, on one
// line. A frame is never re-timed on its own arrival (SPEC): the line starts from what two sound
// cards can differ by, and an arrival it cannot explain, a path switch, moves nothing.

namespace ultra::sync {

class BurstLine {
   public:
    // What one arrival strays by around the drift: the paths the pair cannot separate and its
    // noise, a quarter of the window's advance.
    static constexpr double kArrivalSigma = 6.0;
    // The clocks' difference before any arrival: 20-50 ppm is common, cheap cards reach 100-200.
    static constexpr double kSlopeSigma = 100e-6;
    // How many sigmas an arrival may lie from the line and still be the burst's.
    static constexpr double kGateSigmas = 3.0;

    // `place_sigma`: how far the burst's own place may be off, samples.
    explicit BurstLine(double place_sigma);

    // A frame `nominal` sender samples after the burst's first, first heard `offset` samples after
    // its nominal place there.
    void add(double nominal, double offset);
    // The line at `nominal`: how far from its nominal place a frame there lies.
    double at(double nominal) const { return offset_ + slope_ * nominal; }
    double slope() const { return slope_; }

   private:
    double offset_ = 0.0;
    double slope_ = 0.0;
    // Their covariance.
    double var_offset_;
    double cov_ = 0.0;
    double var_slope_ = kSlopeSigma * kSlopeSigma;
};

}  // namespace ultra::sync
