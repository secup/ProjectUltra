#include "sync/chirp_noise.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <functional>
#include <numbers>

namespace ultra::sync {

namespace {

constexpr double kSecondsPerHour = 3600.0;

// The least level in [low, high] at which `falls` (decreasing in it) is at most `target`.
double solveFalling(const std::function<double(double)>& falls, double target, double low,
                    double high) {
    assert(falls(high) <= target);
    for (int step = 0; step < 100; ++step) {
        const double middle = (low + high) / 2.0;
        (falls(middle) <= target ? high : low) = middle;
    }
    return high;
}

}  // namespace

double sweepCrossingRate(const ChirpGeometry& geometry, double level) {
    const double band = geometry.high_hz - geometry.low_hz;
    return band * std::sqrt(std::numbers::pi * level / 3.0) * std::exp(-level);
}

// One order: a first sweep at x and a second at y in the window, x, y >= u and x + y >= p. Each
// sweep's peaks have density at most B sqrt(pi / 3) sqrt(x) exp(-x) (minus the crossing rate's
// derivative), and sqrt(x y) <= s / 2 with s = x + y, so the rate is at most
//   T_w (pi B^2 / 3) int_{s >= max(p, 2u)} (s / 2) (s - 2u) exp(-s) ds
//   = T_w (pi B^2 / 6) exp(-c) ((c - 2u)(c + 1) + c + 2),   c = max(p, 2u)
// per second; both orders, per hour.
double falseChirpRate(const ChirpGeometry& geometry, double window_s, double sweep_level,
                      double pair_level) {
    const double band = geometry.high_hz - geometry.low_hz;
    const double c = std::max(pair_level, 2.0 * sweep_level);
    const double tail = std::exp(-c) * ((c - 2.0 * sweep_level) * (c + 1.0) + c + 2.0);
    return 2.0 * kSecondsPerHour * window_s * std::numbers::pi * band * band / 6.0 * tail;
}

ChirpThresholds chirpThresholds(const ChirpGeometry& geometry, double window_s,
                                double false_chirps_per_hour) {
    assert(false_chirps_per_hour > 0.0 && window_s > 0.0);
    constexpr double kHighest = 200.0;  // far past any budget: exp(-200)
    const double sweep =
        solveFalling([&](double u) { return sweepCrossingRate(geometry, u) * window_s; },
                     kPartnerNoiseProbability, 1.0, kHighest);
    const double pair =
        solveFalling([&](double p) { return falseChirpRate(geometry, window_s, sweep, p); },
                     false_chirps_per_hour, 2.0 * sweep, kHighest);
    return {.sweep = sweep, .pair = pair};
}

}  // namespace ultra::sync
