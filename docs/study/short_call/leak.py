"""P(D > delta_k) under "rival sent it" with leakage: on each of the k differing segments the rival's
tone holds signal S (noise-bin units) and w0's tone a fraction eps of it. Energies in noise-bin
units: X = ncx2(2k, 2 k lambda) / 2. Known noise floor (n infinite). The supremum over S of the tail,
against the noise-alone design level alpha / 48."""
import numpy as np
from scipy import integrate, stats

def tail(k, delta, eps, s):
    lw, lr = 2 * k * eps * s, 2 * k * s
    def sf_w(x):  # P(X_w > x)
        return stats.ncx2.sf(2 * x, 2 * k, lw) if lw > 0 else stats.chi2.sf(2 * x, 2 * k)
    def pdf_r(y):
        return 2 * (stats.ncx2.pdf(2 * y, 2 * k, lr) if lr > 0 else stats.chi2.pdf(2 * y, 2 * k))
    centre = k * (1 + s)
    spread = 12 * np.sqrt(k * (1 + 2 * s)) + 40
    lo, hi = max(0.0, centre - spread), centre + spread
    return integrate.quad(lambda y: pdf_r(y) * sf_w(y + delta), lo, hi, limit=400,
                          epsabs=1e-18, epsrel=1e-9, points=[centre])[0]

if __name__ == "__main__":
    # The grid PLAN2.md cites: known floor only, nominal margins and 0.8x / 1.2x them, S on a
    # log grid (a grid, not the continuum: Codex's analytic certificate covers that and the lead).
    delta = {7: 21.1935402399, 13: 26.7467265564}  # known-floor margins at alpha 1e-4 / 48
    grid = np.logspace(-3, 6, 181)
    for k in (7, 13):
        for scale in (0.8, 1.0, 1.2):
            d = delta[k] * scale
            base = tail(k, d, 0.0, 0.0)
            for eps in (3.6e-3, 1e-2, 3e-2, 0.1, 0.2, 0.3, 0.4, 0.5):
                vals = [tail(k, d, eps, s) for s in grid]
                i = int(np.argmax(vals))
                print("k=%d delta %.4f (x%.1f) eps %.4g: noise alone %.4e, grid sup %.4e at S %.3g, "
                      "ratio %.4f" % (k, d, scale, eps, base, vals[i], grid[i], vals[i] / base))
