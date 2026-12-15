"""Idealised glrt on AWGN for an (n, k) Reed-Solomon address code over GF(16): known noise floor,
genie timing and CFO (one bin), w0 the sent word. Per-segment energies in noise-bin units: the
sent tone |sqrt(s) + CN(0,1)|^2, the others Exp(1). Accept: Z(w0) >= Z, D against the strongest
word at distance d = n - k + 1 (exhaustive) > delta_d, and D against the strongest decoder
candidate or own other word at distance > d > delta_n. Margins and Z at alpha / 48, known floor."""
import itertools, math, sys
import os
import numpy as np
from scipy import stats

PER_DISTANCE = os.environ.get("PER_DISTANCE") == "1"
MARGINS = {}
EXP = [0] * 30; LOG = [0] * 16
x = 1
for i in range(15):
    EXP[i] = x; LOG[x] = i; x <<= 1
    if x & 16: x ^= 0b10011
for i in range(15, 30): EXP[i] = EXP[i - 15]
def mul(a, b): return 0 if a == 0 or b == 0 else EXP[LOG[a] + LOG[b]]
def inv(a): return EXP[(15 - LOG[a]) % 15]
MUL = np.array([[mul(a, b) for b in range(16)] for a in range(16)], dtype=np.int64)

def points(n):  # alpha^0..alpha^(n-1); n = 16 adds the point 0
    return [EXP[i] for i in range(min(n, 15))] + ([0] if n == 16 else [])

def peval(coeffs, x):  # coeffs low first
    acc = 0
    for c in reversed(coeffs): acc = mul(acc, x) ^ c
    return acc

def neighbours(n, k):  # every weight-d codeword: a * prod over A (x - x_i), |A| = k - 1
    pts = points(n); out = []
    for A in itertools.combinations(range(n), k - 1):
        poly = [1]
        for i in A:  # multiply by (x + x_i)
            nxt = [0] * (len(poly) + 1)
            for j, c in enumerate(poly):
                nxt[j + 1] ^= c; nxt[j] ^= mul(c, pts[i])
            poly = nxt
        vals = [peval(poly, p) for p in pts]
        for a in range(1, 16): out.append([mul(a, v) for v in vals])
    return np.array(out, dtype=np.int64)

def own_others(n, k):  # the class symbol is the leading coefficient
    pts = points(n)
    return np.array([[mul(c, peval([0] * (k - 1) + [1], p)) for p in pts] for c in range(1, 16)],
                    dtype=np.int64)

def margin_tail(k, d):  # known floor
    t = 0.0
    for j in range(k):
        for i in range(j + 1):
            m = j - i
            c = math.exp(math.lgamma(k + i) - math.lgamma(k) - (k + i) * math.log(2) -
                         math.lgamma(m + 1) - math.lgamma(i + 1))
            t += c * d ** m * math.exp(-d)
    return t

def margin(k, target):
    lo, hi = 0.0, 200.0
    for _ in range(200):
        mid = (lo + hi) / 2
        (lo, hi) = (mid, hi) if margin_tail(k, mid) > target else (lo, mid)
    return hi

def decode_candidates(E, n, k):  # ordered statistics: base, singles, pairs among the next 3
    pts = points(n)
    order = np.argsort(-E, axis=1)
    rel = E[np.arange(n), order[:, 0]] - E[np.arange(n), order[:, 1]]
    info = list(np.argsort(-rel)[:k])
    basis = np.zeros((n, k), dtype=np.int64)
    for i in range(n):
        for j in range(k):
            num = den = 1
            for l in range(k):
                if l == j: continue
                num = mul(num, pts[i] ^ pts[info[l]]); den = mul(den, pts[info[j]] ^ pts[info[l]])
            basis[i, j] = mul(num, inv(den))
    ys = []
    y0 = [order[t, 0] for t in info]
    ys.append(y0)
    for j in range(k):
        for r in range(1, 16):
            y = list(y0); y[j] = order[info[j], r]; ys.append(y)
    for j1, j2 in itertools.combinations(range(k), 2):
        for r1 in range(1, 4):
            for r2 in range(1, 4):
                y = list(y0); y[j1] = order[info[j1], r1]; y[j2] = order[info[j2], r2]; ys.append(y)
    Y = np.array(ys, dtype=np.int64)  # candidates x k
    W = np.zeros((len(ys), n), dtype=np.int64)
    for j in range(k):
        W ^= MUL[Y[:, j][:, None], basis[None, :, j]]
    return W

def run(n, k, snrs, trials, seed, loss_db):
    d = n - k + 1
    target = 1e-4 / 48
    dn, dfar = margin(d, target), margin(n, target)
    z = stats.gamma.isf(1e-6 / 48, n)
    N = neighbours(n, k); O = own_others(n, k)
    global MARGINS
    MARGINS = {j: margin(j, target) for j in range(d + 1, n + 1)}
    rng = np.random.default_rng(seed)
    out = []
    for snr in snrs:
        s = 10 ** ((snr + 22.83 - loss_db) / 10)
        acc = 0
        for _ in range(trials):
            E = rng.exponential(1.0, (n, 16))
            h = math.sqrt(s) + (rng.normal(size=n) + 1j * rng.normal(size=n)) / math.sqrt(2)
            E[:, 0] = np.abs(h) ** 2
            idx = np.arange(n)
            z0 = E[:, 0].sum()
            if z0 < z: continue
            near = E[idx[None, :], N].sum(axis=1).max()
            C = np.vstack([decode_candidates(E, n, k), O])
            wt = (C != 0).sum(axis=1)
            zc = E[idx[None, :], C].sum(axis=1)
            if PER_DISTANCE:  # each distance class its own maximum and margin
                ok = all(z0 - zc[wt == j].max() > MARGINS[j] for j in set(wt.tolist()) if j > d)
            else:
                ok = z0 - zc[wt > d].max() > dfar
            if z0 - near > dn and ok: acc += 1
        out.append(acc / trials)
    return d, dn, dfar, z, out

if __name__ == "__main__":
    n, k, loss = int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3])
    snrs = [float(v) for v in sys.argv[4].split(",")]
    trials = int(sys.argv[5]) if len(sys.argv) > 5 else 400
    d, dn, dfar, z, p = run(n, k, snrs, trials, 20261215, loss)
    print("(%d,%d) d=%d delta_d %.3f delta_far %.3f Z %.3f loss %.2f: %s" % (n, k, d, dn, dfar, z, loss,
          " ".join("%g:%.3f" % (a, b) for a, b in zip(snrs, p))))
