#pragma once

// The connected search's false group-start budget and the noise law of the light-LTS sync
// score. Part of the signal policy (sync/signal_policy.hpp includes every part).

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace ultra {
namespace sync {
namespace signal_policy {

// False group-start locks a connected search may make: one per hour of continuous searching
// (a probability budget, not a tuned threshold). The frame-structure group-start search and the
// light-LTS group-start significance test below both spend it per search pass.
inline constexpr double kConnectedFalseGroupStartsPerHour = 1.0;

inline double connectedSearchPassFalseLockBudget(size_t step_samples, double sample_rate_hz) {
    if (sample_rate_hz <= 0.0) return 0.0;
    return kConnectedFalseGroupStartsPerHour * static_cast<double>(step_samples) /
           (3600.0 * sample_rate_hz);
}

// NOISE LAW OF THE LIGHT-LTS SYNC SCORE (OFDMChirpWaveform::detectDataSync; BUG-NARROW-FIRST-
// ANCHOR-FALSE-FALLBACK). The score's noise tail is the Schmidl-Cox pair correlation: the
// normalized inner product of two one-symbol stretches of noise, each of n_sym = B_occ * T_sym
// independent complex samples when the receiver's noise fills exactly the signal's occupied band
// (an IF filter as narrow as the signal - the worst case; a wider noise band only lowers the
// score). So |rho|^2 ~ Beta(1, n_sym - 1): P(|rho| >= t) = (1 - t^2)^(n_sym - 1). The statistic
// is a moving sum one symbol long, correlated like 1 - |lag| / L, and the probability that its
// maximum over a search region of R symbols crosses t is (Pickands, H_1 = 1)
//   P(max >= t) ~= R * n_sym * t^2 * (1 - t^2)^(n_sym - 1).
// No fitted parameter. Measured (detectDataSync on band-limited noise, 2000 passes per point):
// 500 Hz (n_sym 23) P(>=0.50) 0.065 / P(>=0.55) 0.017 / P(>=0.60) 0.0015 against 0.083 / 0.020
// / 0.0036; wideband (n_sym 64.5) P(>=0.35) 0.011-0.016 / P(>=0.40) 0.0010 against 0.016 / 0.0013.
// CTest StreamingSignalPolicy pins the law against detectDataSync on noise.
inline double ltsPairNoiseExceedance(double t, double n_sym, double region_symbols) {
    if (!(t > 0.0) || n_sym <= 1.0 || region_symbols <= 0.0) return 1.0;
    if (t >= 1.0) return 0.0;
    const double t2 = t * t;
    return std::min(1.0, region_symbols * n_sym * t2 * std::pow(1.0 - t2, n_sym - 1.0));
}

// The score a lock needs before noise reaches it with probability at most `budget` per search:
// the smallest t in the law's falling tail with ltsPairNoiseExceedance(t) <= budget (bisection;
// the expression rises to its peak at t^2 = 1 / n_sym and falls monotonically after it).
inline float ltsPairNoiseThreshold(double n_sym, double region_symbols, double budget) {
    if (n_sym <= 1.0 || region_symbols <= 0.0 || !(budget > 0.0)) return 1.0f;
    double lo = std::sqrt(1.0 / n_sym), hi = 1.0;
    if (ltsPairNoiseExceedance(lo, n_sym, region_symbols) <= budget) return static_cast<float>(lo);
    for (int i = 0; i < 60; ++i) {
        const double mid = 0.5 * (lo + hi);
        (ltsPairNoiseExceedance(mid, n_sym, region_symbols) > budget ? lo : hi) = mid;
    }
    return static_cast<float>(hi);
}

}  // namespace signal_policy
}  // namespace sync
}  // namespace ultra
