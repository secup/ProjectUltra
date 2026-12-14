#pragma once

// A path's slow change of mean level, the QSB a fading model of a few seconds' coherence leaves
// out (docs/design/sim.md, Slow level changes): seconds to minutes of drift on top of Watterson.
// Without it a simulated channel's mean SNR never moves, and anything that must judge how long a
// reading stays true (rate's persistence horizon) learns that it stays true forever.

#include <cstddef>
#include <vector>

#include "sim/random.hpp"

namespace ultra::sim {

// The level `db` (relative to the pair's snr_db) at `t_s` seconds of air time.
struct LevelPoint {
    double t_s = 0.0;
    double db = 0.0;
};

// Piecewise linear in dB between its points, held before the first and after the last; with no
// points, 0 dB at every time (the constant channel).
class LevelProfile {
   public:
    LevelProfile() = default;
    // The points' times must be finite and strictly increasing, their levels finite.
    explicit LevelProfile(std::vector<LevelPoint> points);

    double dbAt(double t_s) const;
    bool constant() const { return points_.empty(); }
    const std::vector<LevelPoint>& points() const { return points_; }

   private:
    std::vector<LevelPoint> points_;
};

// A seeded slow fade: the level in dB is a stationary Gauss-Markov process of mean 0, standard
// deviation sigma_db and correlation time tau_s (its correlation at lag t is e^(-t / tau_s)),
// sampled every step_s from 0 to duration_s and drawn from `random`. The same stream gives the
// same profile on every platform. step_s must be well under tau_s for the line between samples to
// stand for the process (the error is O(step_s / tau_s)).
LevelProfile slowFade(Random random, double sigma_db, double tau_s, double duration_s,
                      double step_s);

}  // namespace ultra::sim
