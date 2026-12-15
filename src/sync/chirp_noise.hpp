#pragma once

// The noise law of the dual-chirp statistic, and the detector's two thresholds derived from it
// (docs/design/sync.md, Fading: the two sweeps' evidence). In band noise alone each sweep's S * TB
// is exponential with mean 1, and a sweep crosses a level u at Rice's rate B sqrt(pi u / 3) exp(-u)
// per second, B the swept band. The two sweeps of a pair read audio a gap apart, so their noise is
// independent and a false chirp is two independent excursions one spacing apart.

#include "sync/chirp.hpp"

namespace ultra::sync {

// The chance that noise anywhere in the pair window reaches a sweep's level: a chirp's weaker sweep
// at exactly that level may lose its place to a noise peak (a random CFO), and a sweep whose
// partner faded away may take one as its partner. Either was a missed chirp before.
inline constexpr double kPartnerNoiseProbability = 0.01;

// Clusters per second above `level` in one sweep's statistic (Rice, rectangular band: an upper
// bound for the ramped sweep, whose spectrum is narrower).
double sweepCrossingRate(const ChirpGeometry& geometry, double level);

// False chirps per hour, both orders, when each sweep must reach `sweep_level` and the two
// together `pair_level` (their S * TB summed); `window_s` is how far the second sweep may lie
// from one spacing after the first, both ways together. An upper bound (sync.md).
double falseChirpRate(const ChirpGeometry& geometry, double window_s, double sweep_level,
                      double pair_level);

struct ChirpThresholds {
    double sweep;  // each sweep's S * TB: noise in the window reaches it kPartnerNoiseProbability
    double pair;   // the two sweeps' sum: noise makes false_chirps_per_hour
};

ChirpThresholds chirpThresholds(const ChirpGeometry& geometry, double window_s,
                                double false_chirps_per_hour);

}  // namespace ultra::sync
