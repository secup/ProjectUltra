#include "tx/release_bound.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <limits>
#include <numbers>

#include "tx/ofdm_air.hpp"

namespace ultra::tx {

namespace {

// D_N(d) = 1/(pi d) - cot(pi d/N)/N: the difference of the length-N kernel's quadrature part from
// the infinite kernel's, at distance d (0 < d < N; its limit at zero is 0).
double kernelDifference(double n, double d) {
    if (d <= 0.0) return 0.0;
    return 1.0 / (std::numbers::pi * d) - 1.0 / (n * std::tan(std::numbers::pi * d / n));
}

}  // namespace

double distantAudioFactor(const ReadGeometry& g) {
    assert(g.burst_samples < g.full_length && g.guard_samples > 0);
    assert(g.core_samples + g.guard_samples < g.local_length);
    const auto full = static_cast<double>(g.full_length);
    const auto local = static_cast<double>(g.local_length);
    // The full transform's wrap sits mid-padding: every read is within (N + M)/2 of every sample.
    const double reach = (full + static_cast<double>(g.burst_samples)) / 2.0;
    const auto guard = static_cast<double>(g.guard_samples);
    const double span = static_cast<double>(g.core_samples) + guard;
    return 1.0 / full + 2.0 * kernelDifference(full, reach) + 1.0 / local +
           2.0 * kernelDifference(local, span) + 2.0 / (std::numbers::pi * guard);
}

double transformErrorBound(std::size_t length, double energy, double unit_roundoff) {
    assert(length > 1 && (length & (length - 1)) == 0);
    const double u = unit_roundoff;
    const double gamma4 = 4.0 * u / (1.0 - 4.0 * u);
    // A twiddle factor computed to within u (mu): eta = mu + gamma4 (sqrt 2 + mu).
    const double eta = u + gamma4 * (std::numbers::sqrt2 + u);
    const double stages = std::log2(static_cast<double>(length));
    const double relative = stages * eta / (1.0 - stages * eta);
    // Forward and inverse, each unitary up to its scale: the output's 2-norm error bounds any one
    // sample's; a second transform adds its own on top of the first's.
    return 2.0 * relative * (1.0 + relative) * std::sqrt(energy);
}

ReleaseBound::ReleaseBound(double level)
    : level_(level), allowance_(std::numeric_limits<double>::infinity()) {
    assert(level > 0.0);
}

ReleaseBound::Sums ReleaseBound::advanced(std::span<const float> samples) const {
    Sums s = sums_;
    // The alternating sum's sign follows each sample's index in the burst: appends keep parity.
    double sign = (count_ % 2 == 0) ? 1.0 : -1.0;
    for (const float x : samples) {
        const double v = static_cast<double>(x) / level_;
        s.ordinary += v;
        s.alternating += sign * v;
        sign = -sign;
        s.ordinary_min = std::min(s.ordinary_min, s.ordinary);
        s.ordinary_max = std::max(s.ordinary_max, s.ordinary);
        s.alternating_min = std::min(s.alternating_min, s.alternating);
        s.alternating_max = std::max(s.alternating_max, s.alternating);
    }
    return s;
}

double ReleaseBound::spreadOf(const Sums& s) {
    return (s.ordinary_max - s.ordinary_min) + (s.alternating_max - s.alternating_min);
}

bool ReleaseBound::admits(std::span<const float> samples) const {
    return spreadOf(advanced(samples)) <= allowance_;
}

bool ReleaseBound::append(std::span<const float> samples) {
    const Sums next = advanced(samples);
    if (spreadOf(next) > allowance_) return false;
    sums_ = next;
    count_ += samples.size();
    return true;
}

void ReleaseBound::noteCore(double peak_over_level, double factor, double numerical_error) {
    assert(factor > 0.0);
    const double room = 1.0 + kLimitTolerance - peak_over_level - numerical_error;
    allowance_ = std::min(allowance_, room / factor);
}

double ReleaseBound::spread() const {
    return spreadOf(sums_);
}

double ReleaseBound::allowance() const {
    return allowance_;
}

}  // namespace ultra::tx
