#pragma once

// A radio's dial moving during a call (docs/design/sim.md, Dial changes): a TCXO's warm-up drift,
// a synthesizer's or a receiver's clock jumping. Without it a simulated pair's frequency offset
// never moves, and whatever carries a CFO from one burst to the next (rx's CfoTracker) learns
// that it holds forever.

#include <vector>

namespace ultra::sim {

// The dial's change `hz` (above where it started) at `t_s` seconds of air time.
struct DialPoint {
    double t_s = 0.0;
    double hz = 0.0;
};

// Piecewise linear in Hz between its points, held before the first and after the last; with no
// points, 0 Hz at every time (a dial that never moves). A step is two points 1 ms apart: a
// synthesizer relocks in about that.
class DialProfile {
   public:
    DialProfile() = default;
    // The points' times must be finite and strictly increasing, their changes finite.
    explicit DialProfile(std::vector<DialPoint> points);

    double hzAt(double t_s) const;
    bool constant() const { return points_.empty(); }
    const std::vector<DialPoint>& points() const { return points_; }

   private:
    std::vector<DialPoint> points_;
};

// How far a receiver hears a sender move over air time: the sender's change less the receiver's
// (a dial moved up sends higher and hears lower). Exact: both are linear between their points, so
// the difference is, between the union of their times.
DialProfile heardChange(const DialProfile& sender, const DialProfile& receiver);

// The dial holding still, then `hz` away from 1 ms after `t_s` on.
DialProfile dialStep(double t_s, double hz);

}  // namespace ultra::sim
