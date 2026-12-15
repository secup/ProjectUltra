"""Short-call plan 2 screen analysis, per PLAN2.md's declared decision rules (8126ee91).

Fails closed: every planned file, header, grid point, rule row, trial count, null seed and window is
checked before any number is computed, by explicit tests that hold under python -O.
The screen judges `glrt` alone; plan 1's rules are reported next to it, descriptively.
Usage: python -I analyse2.py <run directory> (the 34 tables named as RUNS.txt names them)."""
import math
import os
import random
import re
import sys

RULES = ("decode", "top7", "veto", "glrt")
RULE = "glrt"  # the one rule screened
SEED0, TRIALS, WINDOWS = 58401, 400, 72
EPS_BOUND = 0.1  # leak.py: the margins' law holds for leakage up to this fraction
LOUD = 10.0  # cells where the leakage ratio is signal-dominated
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

MARGINS = {
    "lead": "# glrt margins: delta_7 21.565239 delta_13 27.253776 (alpha 0.0001 over 48 hypotheses)",
    "known": "# glrt margins: delta_7 21.193541 delta_13 26.746727 (alpha 0.0001 over 48 hypotheses)",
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
        third = f.readline().strip()
    require(second == THRESHOLDS[noise], "%s: thresholds line differs" % path)
    require(third == MARGINS[noise], "%s: margins line differs" % path)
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
            require(len(v) == 17, "%s: row of %d fields" % (path, len(v)))
            key = (float(v[0]), v[1])
            require(key not in rows, "%s: duplicate row %s" % (path, key))
            require(int(v[2]) == TRIALS, "%s: %s trials %s" % (path, key, v[2]))
            x = dict(snr=key[0], rule=key[1], miss=int(v[3]), detect=int(v[4]), accept=int(v[5]),
                     success=int(v[6]), deaf_low=int(v[7]), deaf_high=int(v[8]),
                     inconclusive=int(v[9]), search_loss=int(v[10]), audit_beat=int(v[11]),
                     audit_changed=int(v[12]), p_success=float(v[13]), uncovered=int(v[15]),
                     eps_max=float(v[16]))
            counts = [x[c] for c in ("miss", "detect", "accept", "success", "deaf_low", "deaf_high",
                                     "inconclusive", "search_loss", "audit_beat", "audit_changed",
                                     "uncovered")]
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
            require(x["uncovered"] <= TRIALS - x["miss"], "%s: %s uncovered > n - misses" % (path, key))
            require(x["eps_max"] == -1.0 or x["eps_max"] >= 0.0, "%s: %s eps_max" % (path, key))
            if key[1] == RULE:  # present: accepted or undecided, nothing else
                require(x["accept"] + x["inconclusive"] == x["detect"],
                        "%s: %s glrt accept + undecided != detect" % (path, key))
            rows[key] = x
    expected = {(snr, rule) for snr in grid for rule in RULES}
    require(set(rows) == expected, "%s: rows %s missing, %s extra" %
            (path, sorted(expected - set(rows)), sorted(set(rows) - expected)))
    for snr in grid:  # the trial-level columns agree across a cell's rule rows
        cell = [rows[(snr, r)] for r in RULES]
        for c in ("miss", "detect", "search_loss", "audit_beat", "audit_changed", "uncovered",
                  "eps_max"):
            require(len({x[c] for x in cell}) == 1, "%s: %g %s differs across rules" % (path, snr, c))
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
            require(len(v) == 14, "%s: row of %d fields" % (path, len(v)))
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
passed = True

print("== near: glrt's acceptances (all false), undecided, uncovered, leakage maximum ==")
print("(plan 1's rules' acceptances on the same trials, descriptively)")
eps_loud = []
for ch in CHANNELS:
    for pair, extra in (("random", ", random pair"), ("clustered", ", random pair, clustered address"),
                        ("worstpair", ", worst pair")):
        name = "near_%s_%s" % (ch, pair)
        header(os.path.join(O, name + ".txt"), "near", ch, "genie", "lead", extra)
        rows = table(name, GRID_NEAR, near=True)
        g = [rows[(snr, RULE)] for snr in GRID_NEAR]
        acc = sum(x["accept"] for x in g)
        bad = [x["snr"] for x in g if x["accept"]]
        if acc:
            passed = False
        for x in g:  # genie sync: every trial heard, every ratio measured
            require(x["miss"] == 0, "%s: %g genie near cell with chirp misses" % (name, x["snr"]))
            require(math.isfinite(x["eps_max"]) and x["eps_max"] >= 0.0,
                    "%s: %g leakage ratio unmeasured or not finite" % (name, x["snr"]))
        loud = max(x["eps_max"] for x in g if x["snr"] >= LOUD)
        eps_loud.append(loud)
        others = " ".join("%s %d" % (r, sum(rows[(snr, r)]["accept"] for snr in GRID_NEAR))
                          for r in RULES if r != RULE)
        print("%-9s %-10s glrt %d%s; undecided %d; uncovered %d; eps max %.4f at >= %g dB, %.4f "
              "overall | %s" % (ch, pair, acc, (" at " + ",".join("%g" % b for b in bad)) if bad else "",
                                sum(x["inconclusive"] for x in g), sum(x["uncovered"] for x in g), loud,
                                LOUD, max(x["eps_max"] for x in g), others))
print("leakage: loud-cell maximum %.4f against the bound %g -> %s" %
      (max(eps_loud), EPS_BOUND, "within" if max(eps_loud) < EPS_BOUND else "EXCEEDS"))
if max(eps_loud) >= EPS_BOUND:
    passed = False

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
for r in RULES:
    low = sum(x["deaf_low"] for rows, _ in pd.values() for x in rows.values() if x["rule"] == r)
    high = sum(x["deaf_high"] for rows, _ in pd.values() for x in rows.values() if x["rule"] == r)
    if r == RULE and low:
        passed = False
    print("%s: deaf_low %d, deaf_high %d (over all pd cells)" % (r, low, high))

print("\n== null: acceptances under noise, and the template maximum against the union bound ==")
print("whole-seed bootstrap, 20,000 draws from random.Random(20261215), seeds in order; the lower")
print("limit is the sorted draws' element at index floor(q x 20000) (rank index + 1), one-sided")
for n in ("lead", "known"):
    seeds = null_seeds(n)
    acc = [sum(s[10 + k] for s in seeds) for k in range(len(RULES))]
    if acc[RULES.index(RULE)]:
        passed = False
    print("%s: %d seeds; accepted %s" % (n, len(seeds), " ".join("%s %d" % p for p in zip(RULES, acc))))
    rng = random.Random(20261215)
    draws = 20000
    for k, alpha in enumerate((1e-1, 1e-2, 1e-3, 1e-4)):
        def rate(sample):
            return sum(s[2 + k] for s in sample) / sum(s[1] for s in sample)
        boot = sorted(rate([seeds[rng.randrange(len(seeds))] for _ in seeds]) for _ in range(draws))
        lo4 = boot[int(0.05 / 4 * draws)]  # one branch's four levels: descriptive
        lo8 = boot[int(0.05 / 8 * draws)]  # both branches jointly: the decision (PLAN2.md)
        if lo8 > alpha:
            passed = False
        print("  per-candidate %.0e: observed %.3e, lower 0.05/4 %.3e (descriptive), 0.05/8 %.3e -> %s"
              % (alpha, rate(seeds), lo4, lo8, "EXCESS" if lo8 > alpha else "no excess detected"))
print("(D under noise alone has no tested law and no gate: margin.py, leak.py, the certificate)")

print("\n== 99 % points (success = address and deaf class; loud controls excluded) ==")
for name, (rows, grid) in pd.items():
    out = []
    for r in RULES:
        out.append("%s %s" % (r, crossing([(snr, rows[(snr, r)]["success"]) for snr in grid])))
    primary = name in ("pd_awgn_genie_lead", "pd_good_genie_lead")
    print("%-22s %s%s" % (name, " | ".join(out), " (PRIMARY)" if primary else ""))

print("\n== glrt's fallback: undecided after presence / absent, per SNR (primary cells) ==")
for name in ("pd_awgn_genie_lead", "pd_good_genie_lead"):
    rows, grid = pd[name]
    print(name + ": " + "  ".join("%g:%d/%d" % (snr, rows[(snr, RULE)]["inconclusive"],
                                              TRIALS - rows[(snr, RULE)]["miss"] - rows[(snr, RULE)]["detect"])
                                  for snr in grid))
print("\nscreen (0 near acceptances, 0 unsafe classes, 0 null acceptances, no joint excess, "
      "loud leakage < %g): %s"
      % (EPS_BOUND, "PASS" if passed else "FAIL"))
