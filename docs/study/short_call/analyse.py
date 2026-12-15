"""Short-call study analysis, per PLAN.md's declared decision rules (d0de3e19).

Fails closed: every planned file, header, grid point, rule row, trial count, null seed and window is
checked before any number is computed, by explicit tests that hold under python -O.
Usage: python -I analyse.py <run directory> (the 34 tables named as RUNS.txt names them)."""
import os
import random
import re
import sys

RULES = ("decode", "top7", "veto")
SEED0, TRIALS, WINDOWS = 56001, 400, 72
CONTROLS = (10.0, 25.0)
GRID_AWGN = [-20 + 0.5 * i for i in range(15)]  # -20..-13: 15 points (PLAN.md's "17" counts the controls)
GRID_FADE = [-14.0 + i for i in range(11)]
GRID_NEAR = [-12.0 + 2 * i for i in range(12)] + [25.0]
CHANNELS = ("awgn", "good", "moderate", "poor")
# The thresholds every table's second header line must state exactly, per noise branch (PLAN.md).
THRESHOLDS = {
    "lead": "# thresholds exact: Z 44.68151389912353 Z_c 55.422364074437212",
    "known": "# thresholds exact: Z 43.205057529222358 Z_c 53.023372332038491 (Gamma(13): an "
             "approximation, the known mean is itself measured)",
}


class Malformed(Exception):
    pass


def require(condition, what):
    if not condition:
        raise Malformed(what)


def header(path, test, channel, sync, noise, extra):
    with open(path) as f:
        first = f.readline()
        second = f.readline().strip()
    require(second == THRESHOLDS[noise], "%s: thresholds line differs" % path)
    m = re.match(r"# call_study (\w+) (\w+) (\w+) sync, (\w+) noise \(\d+ lead bins\): Z [\d.]+, "
                 r"Z_c [\d.]+, seeds (\d+)\+(\d+)(.*)$", first.strip())
    require(m is not None, "%s: header unreadable" % path)
    got = m.groups()
    require(got[:4] == (test, channel, sync, noise), "%s: header %s, expected %s" %
            (path, got[:4], (test, channel, sync, noise)))
    require((int(got[4]), int(got[5])) == (SEED0, TRIALS), "%s: seeds %s+%s" % (path, got[4], got[5]))
    require(got[6] == extra, "%s: pairing '%s', expected '%s'" % (path, got[6], extra))


def table(name, grid, near=False):
    path = os.path.join(O, name + ".txt")
    rows = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = line.split()
            require(len(v) == 15, "%s: row of %d fields" % (path, len(v)))
            key = (float(v[0]), v[1])
            require(key not in rows, "%s: duplicate row %s" % (path, key))
            require(int(v[2]) == TRIALS, "%s: %s trials %s" % (path, key, v[2]))
            x = dict(snr=key[0], rule=key[1], miss=int(v[3]), detect=int(v[4]), accept=int(v[5]),
                     success=int(v[6]), deaf_low=int(v[7]), deaf_high=int(v[8]),
                     inconclusive=int(v[9]), search_loss=int(v[10]), audit_beat=int(v[11]),
                     audit_changed=int(v[12]), p_success=float(v[13]))
            counts = [x[c] for c in ("miss", "detect", "accept", "success", "deaf_low", "deaf_high",
                                     "inconclusive", "search_loss", "audit_beat", "audit_changed")]
            require(all(0 <= c <= TRIALS for c in counts), "%s: %s count out of 0..n" % (path, key))
            require(x["accept"] <= x["detect"] <= TRIALS - x["miss"],
                    "%s: %s accept <= detect <= n - misses fails" % (path, key))
            classes = x["success"] + x["deaf_low"] + x["deaf_high"]
            if near:  # a near call is never the callee's: every acceptance is false
                require(classes == 0, "%s: %s near row with success or class counts" % (path, key))
            else:  # an accepted call is the callee's address, its class right, low or high
                require(classes == x["accept"], "%s: %s success + low + high != accept" % (path, key))
            require(abs(x["p_success"] - x["success"] / TRIALS) <= 5e-5,
                    "%s: %s p_success disagrees with success" % (path, key))
            rows[key] = x
    expected = {(snr, rule) for snr in grid for rule in RULES}
    require(set(rows) == expected, "%s: rows %s missing, %s extra" %
            (path, sorted(expected - set(rows)), sorted(set(rows) - expected)))
    return rows


def crossing(points):
    """99 % point: success rising through 396/400 on the contiguous grid, linear between the last
    point below and the first at or above; unresolved when none or more than one up-crossing."""
    ups = [i for i in range(len(points)) if points[i][1] >= 396 and (i == 0 or points[i - 1][1] < 396)]
    downs = [i for i in range(1, len(points)) if points[i][1] < 396 and points[i - 1][1] >= 396]
    if len(ups) != 1 or downs:
        return "unresolved (%d up, %d down)" % (len(ups), len(downs))
    i = ups[0]
    if i == 0:
        return "<=%g (first grid point)" % points[0][0]
    (x0, s0), (x1, s1) = points[i - 1], points[i]
    p0, p1 = s0 / TRIALS, s1 / TRIALS
    return "%.3f" % (x0 + (x1 - x0) * (0.99 - p0) / (p1 - p0))


def null_seeds(noise):
    path = os.path.join(O, "null_%s.txt" % noise)
    header(path, "null", "awgn", "genie", noise, "")
    seeds = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = list(map(int, line.split()))
            require(len(v) == 13, "%s: row of %d fields" % (path, len(v)))
            require(v[0] not in seeds, "%s: seed %d twice" % (path, v[0]))
            require(v[1] == WINDOWS, "%s: seed %d has %d windows" % (path, v[0], v[1]))
            require(all(0 <= c <= WINDOWS for c in v[2:]), "%s: seed %d count out of 0..72" % (path, v[0]))
            for first in (2, 6):  # exceedances can only fall as the level tightens
                require(v[first] >= v[first + 1] >= v[first + 2] >= v[first + 3],
                        "%s: seed %d exceedances rise with the level" % (path, v[0]))
            seeds[v[0]] = v
    require(sorted(seeds) == list(range(SEED0, SEED0 + TRIALS)), "%s: seed set" % path)
    return [seeds[s] for s in sorted(seeds)]  # seed order, so the bootstrap replays exactly


O = sys.argv[1]
admissible = {r: True for r in RULES}

print("== near: acceptances (all near acceptances are false) ==")
for ch in CHANNELS:
    for pair, extra in (("random", ", random pair"), ("clustered", ", random pair, clustered address"),
                        ("worstpair", ", worst pair")):
        name = "near_%s_%s" % (ch, pair)
        header(os.path.join(O, name + ".txt"), "near", ch, "genie", "lead", extra)
        rows = table(name, GRID_NEAR, near=True)
        line = []
        for r in RULES:
            bad = [snr for snr in GRID_NEAR if rows[(snr, r)]["accept"] > 0]
            tot = sum(rows[(snr, r)]["accept"] for snr in GRID_NEAR)
            if tot:
                admissible[r] = False
            line.append("%s %d%s" % (r, tot, (" at " + ",".join("%g" % b for b in bad)) if bad else ""))
        print("%-9s %-10s %s" % (ch, pair, " | ".join(line)))

print("\n== pd: unsafe deaf-after class (too low), any cell ==")
pd = {}
for n in ("lead", "known"):
    for s in ("genie", "real"):
        for ch in CHANNELS + ("goodworst",):
            name = "pd_%s_%s_%s" % (ch, s, n)
            channel = "good" if ch == "goodworst" else ch
            header(os.path.join(O, name + ".txt"), "pd", channel, s, n,
                   ", clustered address" if ch == "goodworst" else "")
            grid = GRID_AWGN if ch == "awgn" else GRID_FADE
            pd[name] = (table(name, grid + list(CONTROLS)), grid)
low = {r: 0 for r in RULES}
high = {r: 0 for r in RULES}
for rows, _ in pd.values():
    for x in rows.values():
        low[x["rule"]] += x["deaf_low"]
        high[x["rule"]] += x["deaf_high"]
for r in RULES:
    if low[r]:
        admissible[r] = False
    print("%s: deaf_low %d, deaf_high %d (over all pd cells)" % (r, low[r], high[r]))

print("\n== null: acceptances under noise, and the template maximum against the union bound ==")
print("whole-seed bootstrap, 20,000 draws from random.Random(20261215), seeds in order; the lower")
print("limit is the sorted draws' element at index floor(q x 20000) (rank index + 1), one-sided")
for n in ("lead", "known"):
    seeds = null_seeds(n)
    acc = [sum(s[10 + k] for s in seeds) for k in range(3)]
    for k, r in enumerate(RULES):
        if acc[k]:
            admissible[r] = False
    print("%s: %d seeds; accepted decode %d top7 %d veto %d" % (n, len(seeds), *acc))
    rng = random.Random(20261215)
    draws = 20000
    for k, alpha in enumerate((1e-1, 1e-2, 1e-3, 1e-4)):
        def rate(sample):
            return sum(s[2 + k] for s in sample) / sum(s[1] for s in sample)
        boot = sorted(rate([seeds[rng.randrange(len(seeds))] for _ in seeds]) for _ in range(draws))
        lo4 = boot[int(0.05 / 4 * draws)]  # the four levels of one branch
        lo8 = boot[int(0.05 / 8 * draws)]  # both branches, for a shared verdict
        print("  per-candidate %.0e: observed %.3e, lower 0.05/4 %.3e, 0.05/8 %.3e -> %s"
              % (alpha, rate(seeds), lo4, lo8, "EXCESS" if lo4 > alpha else "no excess detected"))

print("\n== 99 % points (success = address and deaf class; loud controls excluded) ==")
for name, (rows, grid) in pd.items():
    out = []
    for r in RULES:
        out.append("%s %s" % (r, crossing([(snr, rows[(snr, r)]["success"]) for snr in grid])))
    primary = name in ("pd_awgn_genie_lead", "pd_good_genie_lead")
    print("%-22s %s%s" % (name, " | ".join(out), " (PRIMARY)" if primary else ""))
print("\nadmissible (0 near acceptances, 0 unsafe classes, 0 null acceptances):",
      [r for r in RULES if admissible[r]])
