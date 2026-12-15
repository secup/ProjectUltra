"""Margin of the two-hypothesis rule: D = (Z(own) - Z(rival)) / noise_estimate over the k segments
where the two words differ; under "the rival sent it" its least favourable case is noise alone on
those segments: D = (G1 - G2) / (Gn / n), G1, G2 ~ Gamma(k, 1), Gn ~ Gamma(n, 1) (n = noise bins;
n = inf for a known floor). delta_k solves P(D > delta) = alpha / 48 (16 deaf classes x 3 CFO bins)."""
from scipy import integrate, optimize, special, stats
import numpy as np

def tail_diff(k, x):
    # P(G1 - G2 > x), G1, G2 ~ Gamma(k, 1), x >= 0
    f = lambda y: stats.gamma.pdf(y, k) * special.gammaincc(k, y + x)
    return integrate.quad(f, 0, np.inf, limit=200, epsabs=1e-16, epsrel=1e-10)[0]

def tail(k, n, delta):
    if n is None:
        return tail_diff(k, delta)
    g = lambda s: stats.gamma.pdf(s, n, scale=1.0 / n) * tail_diff(k, delta * s)
    lo, hi = stats.gamma.ppf([1e-12, 1 - 1e-12], n, scale=1.0 / n)
    return integrate.quad(g, lo, hi, limit=200, epsabs=1e-16, epsrel=1e-9)[0]

def margin(k, n, alpha):
    target = alpha / 48
    return optimize.brentq(lambda d: tail(k, n, d) - target, 0.0, 200.0, xtol=1e-9)

# check the closed form against simulation at a loose level
rng = np.random.default_rng(1)
k, n = 7, 464
sim = (rng.gamma(k, size=2_000_000) - rng.gamma(k, size=2_000_000)) / (rng.gamma(n, size=2_000_000) / n)
print("check k=7 n=464 delta=8: law %.5f sim %.5f" % (tail(k, n, 8.0), (sim > 8.0).mean()))
for alpha in (1e-3, 1e-4):
    for n, name in ((464, "lead"), (None, "known")):
        row = ["%.4f" % margin(k, n, alpha) for k in range(7, 14)]
        print("alpha %.0e %-5s delta_k k=7..13:" % (alpha, name), " ".join(row))
