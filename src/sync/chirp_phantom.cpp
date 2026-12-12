// The dual-chirp multipath CFO phantom bound from the chirp's own autocorrelation (chirp_phantom.hpp,
// INV-CFO-PHANTOM-001).

#include "sync/chirp_phantom.hpp"

#include "sync/chirp_sync.hpp"

#include <algorithm>
#include <climits>
#include <cmath>
#include <complex>
#include <map>
#include <mutex>
#include <tuple>
#include <vector>

namespace ultra::sync {
namespace {

using cd = std::complex<double>;

// R(l) = sum_n t(n + l) conj(t(n)), l = 0..max_lag; R(-l) = conj(R(l)).
std::vector<cd> autocorrelation(const std::vector<cd>& t, size_t max_lag) {
    std::vector<cd> r(max_lag + 1, cd(0.0, 0.0));
    const size_t n = t.size();
    for (size_t l = 0; l <= max_lag && l < n; ++l) {
        cd acc(0.0, 0.0);
        for (size_t i = 0; i + l < n; ++i) acc += t[i + l] * std::conj(t[i]);
        r[l] = acc;
    }
    return r;
}

double computeBoundHz(const ChirpConfig& c, double max_delay_s) {
    const double fs = static_cast<double>(c.sample_rate);
    const double sweep = std::abs(static_cast<double>(c.f_end) - static_cast<double>(c.f_start));
    const double duration_s = static_cast<double>(c.duration_ms) / 1000.0;
    if (!(fs > 0.0) || !(sweep > 0.0) || !(duration_s > 0.0)) return 0.0;

    // The production matched filter's template: the analytic up-chirp with its edge ramps (the
    // down-chirp's autocorrelation is this one's conjugate: the same peak positions).
    const ChirpSync sync(c);
    const Samples& s = sync.upTemplateSin();
    const Samples& co = sync.upTemplateCos();
    const size_t n = std::min(s.size(), co.size());
    if (n < 2) return 0.0;
    std::vector<cd> t(n);
    for (size_t i = 0; i < n; ++i) t[i] = cd(co[i], s[i]);

    const double kappa = fs * duration_s / sweep;  // samples of peak shift per Hz of CFO
    const int tau_max = static_cast<int>(std::lround(std::max(0.0, max_delay_s) * fs));
    // The compressed pulse's main-lobe half width; a two-path peak stays within a lobe of its
    // paths (0.6 lobe at most on the production chirps), three lobes of margin is ample.
    const int lobe = static_cast<int>(std::ceil(fs / sweep));
    const int margin = 3 * lobe;
    const int max_lag = std::min<int>(tau_max + margin, static_cast<int>(n) - 1);
    const std::vector<cd> r = autocorrelation(t, static_cast<size_t>(max_lag));
    // Dense R over [-max_lag, max_lag]: every lag the search reads (l in [-margin, tau + margin],
    // l - tau in [-margin - tau, margin]) is inside it.
    std::vector<cd> dense(2 * static_cast<size_t>(max_lag) + 1);
    for (int l = -max_lag; l <= max_lag; ++l) {
        const size_t a = static_cast<size_t>(std::abs(l));
        dense[static_cast<size_t>(l + max_lag)] = l >= 0 ? r[a] : std::conj(r[a]);
    }
    const auto R = [&](int l) -> const cd& { return dense[static_cast<size_t>(l + max_lag)]; };
    const double r0 = std::real(r[0]);
    if (!(r0 > 0.0)) return 0.0;
    if (tau_max + margin > max_lag) return 0.0;  // a chirp shorter than the design delay: no bound

    // Gain ratios both sides of equal power (a dominant path either first or second) and phases at
    // 5 degrees; delays at <= 1/48 of the design delay (the spread grows smoothly with tau).
    static constexpr double kGains[] = {0.25, 0.5, 0.8, 0.9, 1.0, 1.1, 1.25, 2.0, 4.0};
    constexpr int kPhases = 72;
    const int tau_step = std::max(1, tau_max / 48);
    std::vector<int> delays;
    for (int tau = 0; tau < tau_max; tau += tau_step) delays.push_back(tau);
    delays.push_back(tau_max);
    // The channel's delay holds over the dual chirp (its structure); its gains and phase may not (a
    // fade between the up and the down chirp): the phantom of one delay is the spread of the peak
    // over (g, phi) at that delay, and the bound the worst delay's.
    int worst = 0;
    for (int tau : delays) {
        int lo = INT_MAX;
        int hi = INT_MIN;
        const cd r_tau = R(tau);
        for (double g : kGains) {
            for (int p = 0; p < kPhases; ++p) {
                const double phi = 2.0 * M_PI * static_cast<double>(p) / kPhases;
                const cd a = g * cd(std::cos(phi), std::sin(phi));
                // Energy of the received two-path chirp: |t|^2 (1 + g^2) + 2 Re(a conj(R(tau))).
                const double e_x = r0 * (1.0 + g * g) + 2.0 * std::real(a * std::conj(r_tau));
                if (!(e_x > 0.0)) continue;
                int best_l = 0;
                double best = -1.0;
                for (int l = -margin; l <= tau + margin; ++l) {
                    const double m = std::norm(R(l) + a * R(l - tau));
                    if (m > best) {
                        best = m;
                        best_l = l;
                    }
                }
                if (!(best > 0.0)) continue;
                lo = std::min(lo, best_l);
                hi = std::max(hi, best_l);
            }
        }
        if (lo <= hi) worst = std::max(worst, hi - lo);
    }
    return static_cast<double>(worst) / (2.0 * kappa);
}

}  // namespace

double chirpPhantomBoundHz(const ChirpConfig& chirp, double max_delay_s) {
    using Key = std::tuple<float, float, float, float, float, double>;
    static std::mutex mutex;
    static std::map<Key, double> cache;
    const Key key{chirp.sample_rate, chirp.f_start, chirp.f_end, chirp.duration_ms,
                  chirp.edge_ramp_ms, max_delay_s};
    {
        std::lock_guard<std::mutex> lock(mutex);
        const auto it = cache.find(key);
        if (it != cache.end()) return it->second;
    }
    const double bound = computeBoundHz(chirp, max_delay_s);
    std::lock_guard<std::mutex> lock(mutex);
    cache.emplace(key, bound);
    return bound;
}

double chirpPhantomBoundHz(const ChirpConfig& chirp) {
    return chirpPhantomBoundHz(chirp, kDesignMaxDelaySpreadS);
}

float widebandChirpPhantomBoundHz() {
    static const float bound = static_cast<float>(chirpPhantomBoundHz(ChirpConfig{}));
    return bound;
}

}  // namespace ultra::sync
