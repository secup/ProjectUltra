#include "tx/release_bound.hpp"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <complex>
#include <limits>
#include <numbers>
#include <vector>

#include "base/units.hpp"
#include "sync/burst_places.hpp"
#include "tx/band_filter.hpp"
#include "tx/envelope_detail.hpp"
#include "tx/ofdm_air.hpp"

namespace ultra::tx {

namespace {

// The analytic read's zero padding past its audio (analyticAtRate: a power of two at least 64
// over it).
constexpr std::size_t kAnalyticPadding = 64;
constexpr double kDoubleRoundoff = std::numeric_limits<double>::epsilon() / 2.0;

// D_N(d) = 1/(pi d) - cot(pi d/N)/N: the difference of the length-N kernel's quadrature part from
// the infinite kernel's, at distance d (0 < d < N; its limit at zero is 0).
double kernelDifference(double n, double d) {
    if (d <= 0.0) return 0.0;
    return 1.0 / (std::numbers::pi * d) - 1.0 / (n * std::tan(std::numbers::pi * d / n));
}

// The certified read's transform length (analyticAtRate's over a core and its guards).
std::size_t certifiedLength() {
    std::size_t length = 1;
    while (length < kCertifiedCore + 2 * kCertifiedGuard + kAnalyticPadding)
        length *= 2;
    return length;
}

}  // namespace

double localReadFactor(std::size_t local_length, std::size_t core, std::size_t guard) {
    assert(guard > 0 && core + 2 * guard <= local_length);
    const auto local = static_cast<double>(local_length);
    const auto g = static_cast<double>(guard);
    return 1.0 / local + 2.0 * kernelDifference(local, static_cast<double>(core) + g) +
           2.0 / (std::numbers::pi * g);
}

double finiteTransformFactor(std::size_t full_length, std::size_t burst_samples) {
    assert(burst_samples < full_length);
    const auto full = static_cast<double>(full_length);
    // The full transform's wrap sits mid-padding: every read is within (N + M)/2 of every sample.
    const double reach = (full + static_cast<double>(burst_samples)) / 2.0;
    return 1.0 / full + 2.0 * kernelDifference(full, reach);
}

double spreadDesign(const phy::OfdmGeometry& geometry) {
    const BandFilter band = ofdmBand(geometry, sync::ofdmChirp(geometry));
    const double low = std::numbers::pi * band.flat_low_hz / kSampleRateHz;
    const double high = std::numbers::pi * band.flat_high_hz / kSampleRateHz;
    // A tone of unit envelope at f has prefix sums of range 1 / sin(pi f / fs), alternating sums
    // of range 1 / cos(pi f / fs): the low edge sets the first, the high edge the second.
    return 1.0 / std::sin(low) + 1.0 / std::cos(high);
}

double releaseReserve(const phy::OfdmGeometry& geometry) {
    return spreadDesign(geometry) *
           localReadFactor(certifiedLength(), kCertifiedCore, kCertifiedGuard);
}

double limitLevel(const phy::OfdmGeometry& geometry, double peak) {
    return peak * (1.0 - releaseReserve(geometry));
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

double certifiedFactor() {
    return localReadFactor(certifiedLength(), kCertifiedCore, kCertifiedGuard);
}

CoreRead readCore(std::span<const float> audio, std::size_t start, std::size_t length,
                  double level) {
    assert(length > 0 && length <= kCertifiedCore);
    std::vector<float> read(kCertifiedGuard + kCertifiedCore + kCertifiedGuard, 0.0F);
    std::vector<bool> guard(read.size(), true);
    double energy = 0.0;
    for (std::size_t n = 0; n < read.size(); ++n) {
        const std::size_t at = start + n;
        const bool inside = at >= kCertifiedGuard && at - kCertifiedGuard < audio.size();
        read[n] = inside ? audio[at - kCertifiedGuard] : 0.0F;
        const double x = static_cast<double>(read[n]) / level;
        energy += x * x;
        guard[n] = n < kCertifiedGuard || n >= kCertifiedGuard + length;
    }
    const std::vector<std::complex<double>> z = detail::analyticAtRate<double>(read);
    return {
        .peak = detail::localPeakRead(std::span<const std::complex<double>>(z), guard).peak / level,
        .error = transformErrorBound(certifiedLength(), energy, kDoubleRoundoff)};
}

Certificate certifyBurst(std::span<const float> audio, double level) {
    ReleaseBound bound(level);
    Certificate out{.certified = false, .worst_core_peak = 0.0, .spread = 0.0};
    for (std::size_t start = 0; start < audio.size(); start += kCertifiedCore) {
        const CoreRead core =
            readCore(audio, start, std::min(kCertifiedCore, audio.size() - start), level);
        out.worst_core_peak = std::max(out.worst_core_peak, core.peak);
        bound.noteCore(core.peak, certifiedFactor(), core.error);
    }
    ReleaseBound whole(level);
    (void)whole.append(audio);
    out.spread = whole.spread();
    out.certified = out.spread <= bound.allowance();
    return out;
}

}  // namespace ultra::tx
