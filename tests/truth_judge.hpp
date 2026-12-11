#pragma once
// The SNR truth tests' mean-error judge (SnrTruth, SnrTruthOfdm): every (family, estimate, level) cell
// must show a mean error within its bias tolerance plus z standard errors of its readings.
//
// One run judges ~45-170 cells. At a fixed z = 2 each cell whose estimator is exactly on its tolerance
// fails 2.3 % of the time and an unbiased one-frame cell ~0.2 %, so a correct estimator failed SOME
// cell of a fading run about one run in four (a single 500 Hz LTS-meter frame 3.2 sigma out, ITU
// Moderate, 2026-12-11). The cells are judged together instead, at the family-wise z of the run:
//     z_m = Phi^-1(1 - alpha / (2 m)),  alpha = 0.05   (Bonferroni over the m judged cells)
// so that a run of estimators all within their tolerances fails with probability <= 5 %. A real
// bias still shows: the tolerance is the bias bound, and the cells with many frames carry the power.
//
// The frames' channel bounds (a reading outside its estimator's range claims "at most" / "at least"
// its two-sigma limit, ChannelSnr::boundDb) are one more test in the same family. Each bound is a
// two-sigma claim - it holds with probability >= Phi(2) = 97.7 % - so requiring none of ~100-300 to fail
// tested a claim no estimator makes (one CONNECT whose inter-chirp gap drew noise 3.3 sigma high failed
// it, the same draw on every channel). The count of violated bounds is judged against Binomial(N,
// Phi(-2)) instead: the run fails when that many or more would occur with probability under alpha / m.
// A bound wrong by design (its sigma too small, a bias) shows as a rate, not as one unlucky frame.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace truth_judge {

struct Cell {
    std::string label;  // "<family> <estimate> at truth ...: mean error ..."
    double abs_err = 0.0;
    double tol = 0.0;
    double se = 0.0;  // the cell's standard error: max(observed sd, modelled sd) / sqrt(n)
};

inline std::vector<Cell>& cells() {
    static std::vector<Cell> c;
    return c;
}

inline void add(std::string label, double abs_err, double tol, double se) {
    cells().push_back({std::move(label), abs_err, tol, se});
}

struct Bounds {
    int n = 0;         // frames whose channel SNR was a bound
    int violated = 0;  // of them, the truth beyond the bound
};

inline Bounds& bounds() {
    static Bounds b;
    return b;
}

// P(X >= k) for X ~ Binomial(n, p).
inline double binomialUpperTail(int n, int k, double p) {
    if (k <= 0) return 1.0;
    if (k > n) return 0.0;
    double sum = 0.0;
    for (int i = k; i <= n; ++i) {
        sum += std::exp(std::lgamma(n + 1.0) - std::lgamma(i + 1.0) - std::lgamma(n - i + 1.0) +
                        i * std::log(p) + (n - i) * std::log1p(-p));
    }
    return std::min(1.0, sum);
}

// A two-sigma bound's miss probability: Phi(-2).
inline double boundMissProbability() { return 0.5 * std::erfc(2.0 / std::sqrt(2.0)); }

// The two-sided normal quantile with tail alpha / (2 m) in each tail.
inline double familyWiseZ(size_t m, double alpha = 0.05) {
    const double tail = alpha / (2.0 * static_cast<double>(m > 0 ? m : 1));
    double lo = 0.0, hi = 10.0;
    for (int i = 0; i < 100; ++i) {
        const double mid = 0.5 * (lo + hi);
        if (0.5 * std::erfc(mid / std::sqrt(2.0)) > tail) {
            lo = mid;
        } else {
            hi = mid;
        }
    }
    return 0.5 * (lo + hi);
}

// Judge every queued cell at the run's family-wise z; `check(ok, what)` is the test's own.
template <typename Check>
void judgeAll(Check&& check) {
    const Bounds b = bounds();
    const size_t m = cells().size() + (b.n > 0 ? 1 : 0);
    if (m == 0) return;
    const double z = familyWiseZ(m);
    std::printf("== %zu cells judged at z = %.2f (family-wise 5 %%, Bonferroni) ==\n", m, z);
    if (b.n > 0) {
        const double p0 = boundMissProbability();
        const double tail = binomialUpperTail(b.n, b.violated, p0);
        char what[200];
        std::snprintf(what, sizeof(what),
                      "channel bounds: %d of %d violated (%.1f expected at most; P(>= %d) = %.3g, judged at %.3g)",
                      b.violated, b.n, p0 * b.n, b.violated, tail, 0.05 / static_cast<double>(m));
        check(tail >= 0.05 / static_cast<double>(m), what);
    }
    for (const Cell& c : cells()) {
        const double allow = c.tol + z * c.se;
        char lim[80];
        std::snprintf(lim, sizeof(lim), " within %.1f + %.2f s.e. = %.2f", c.tol, z, allow);
        check(c.abs_err <= allow, c.label + lim);
    }
    cells().clear();
    bounds() = Bounds{};
}

}  // namespace truth_judge
