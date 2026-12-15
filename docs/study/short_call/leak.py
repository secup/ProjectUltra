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

delta = {7: 21.1935402399, 13: 26.7467265564}  # known-floor margins at alpha 1e-4 / 48
target = 1e-4 / 48
for k in (7, 13):
    base = tail(k, delta[k], 0.0, 0.0)
    print("k=%d noise alone %.4e (target %.4e)" % (k, base, target))
    for eps in (3.6e-3, 1e-2, 3e-2, 0.1):
        grid = np.logspace(-2, 6, 161)
        vals = [tail(k, delta[k], eps, s) for s in grid]
        i = int(np.argmax(vals))
        print("  eps %.4g: sup %.4e at S %.3g (ratio to noise alone %.4f)" % (eps, vals[i], grid[i], vals[i] / base))
