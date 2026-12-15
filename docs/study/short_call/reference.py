"""Plan 2 amendment: the noise-reference screen, per PLAN2.md's declared decision (fc4ccc50).

Fails closed like analyse2.py: every planned table, header, grid point, rule row, trial count, null
seed and window is checked before any number is computed (explicit tests that hold under python -O).
Usage: python -I reference.py <run directory> [chain ...] (default chains: none 300_2700_150
300_2700_300; tables named <reference>-<chain>_<cell>, as RUNS.txt names them)."""
import math
import os
import random
import re
import sys

RULES = ("decode", "top7", "veto", "glrt")
RULE = "glrt"
SEED0, TRIALS, WINDOWS = 62201, 400, 72
CANDIDATES = ("fitted", "local")
REFERENCES = CANDIDATES + ("flat",)  # flat: descriptive only
LOUD, EPS_BOUND = 10.0, 0.1
CONTROLS = (10.0, 25.0)
GRID_AWGN = [-20 + 0.5 * i for i in range(15)]
GRID_FADE = [-14.0 + i for i in range(11)]
GRID_NEAR = [-12.0 + 2 * i for i in range(12)] + [25.0]
CHANNELS = ("awgn", "good", "moderate", "poor")
SYNCS = ("genie", "real")
TIE_DB = 0.25  # declared: a mean 90 % point difference below this is a tie, which goes to fitted
LAW = {  # thresholds and margins lines per reference (law n 464, or 29 for local)
    "flat": ("# thresholds exact: Z 44.68151389912353 Z_c 55.422364074437212",
             "# glrt margins: delta_7 21.565239 delta_13 27.253776 (alpha 0.0001 over 48 hypotheses)"),
    "local": ("# thresholds exact: Z 73.664519779378253 Z_c 108.69822160257601",
              "# glrt margins: delta_7 28.086488 delta_13 36.108331 (alpha 0.0001 over 48 hypotheses)"),
}
LAW["fitted"] = LAW["flat"]


class Malformed(Exception):
    pass


def require(condition, what):
    if not condition:
        raise Malformed(what)


def chain_spec(chain):
    return None if chain == "none" else chain.replace("_", ":")


def header(path, ref, chain, test, channel, sync, extra):
    with open(path) as f:
        lines = [f.readline().strip() for _ in range(5)]
    require(lines[1:3] == list(LAW[ref]), "%s: thresholds or margins line differs" % path)
    m = re.match(r"# call_study (\w+) (\w+) (\w+) sync, (\w+) noise \(\d+ lead bins\): Z [\d.]+, "
                 r"Z_c [\d.]+, seeds (\d+)\+(\d+)(.*)$", lines[0])
    require(m is not None, "%s: header unreadable" % path)
    got = m.groups()
    require(got[:4] == (test, channel, sync, "lead"), "%s: header %s" % (path, got[:4]))
    require((int(got[4]), int(got[5])) == (SEED0, TRIALS), "%s: seeds %s+%s" % (path, got[4], got[5]))
    require(got[6] == extra, "%s: pairing '%s', expected '%s'" % (path, got[6], extra))
    i = 3
    if ref != "flat":
        want = "# reference %s (law n %d)" % (ref, 29 if ref == "local" else 464)
        require(lines[i] == want, "%s: reference line '%s'" % (path, lines[i]))
        i += 1
    spec = chain_spec(chain)
    if spec is None:
        require(not lines[i].startswith("# if"), "%s: an IF filter where none was planned" % path)
    else:
        require(re.match(r"# if %s: \d+ taps$" % re.escape(spec), lines[i]) is not None,
                "%s: IF line '%s'" % (path, lines[i]))


def table(path, grid, near):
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
                     inconclusive=int(v[9]), uncovered=int(v[15]), eps_max=float(v[16]))
            require(all(0 <= x[c] <= TRIALS for c in ("miss", "detect", "accept", "success", "deaf_low",
                                                      "deaf_high", "inconclusive", "uncovered")),
                    "%s: %s count out of 0..n" % (path, key))
            require(x["accept"] <= x["detect"] <= TRIALS - x["miss"], "%s: %s accept/detect" % (path, key))
            classes = x["success"] + x["deaf_low"] + x["deaf_high"]
            if near:
                require(classes == 0, "%s: %s near row with classes" % (path, key))
            else:
                require(classes == x["accept"], "%s: %s classes != accept" % (path, key))
            require(x["eps_max"] == -1.0 or x["eps_max"] >= 0.0, "%s: %s eps_max" % (path, key))
            if key[1] == RULE:
                require(x["accept"] + x["inconclusive"] == x["detect"], "%s: %s glrt sums" % (path, key))
            rows[key] = x
    expected = {(snr, rule) for snr in grid for rule in RULES}
    require(set(rows) == expected, "%s: rows %s missing, %s extra" %
            (path, sorted(expected - set(rows)), sorted(set(rows) - expected)))
    return rows


def crossing(points, level):
    """The SNR where success rises through level x 400: linear between the last point below and the
    first at or above; None when there is not exactly one up-crossing (or it is the first point)."""
    need = level * TRIALS
    ups = [i for i in range(len(points)) if points[i][1] >= need and (i == 0 or points[i - 1][1] < need)]
    downs = [i for i in range(1, len(points)) if points[i][1] < need and points[i - 1][1] >= need]
    if len(ups) != 1 or downs or ups[0] == 0:
        return None
    (x0, s0), (x1, s1) = points[ups[0] - 1], points[ups[0]]
    return x0 + (x1 - x0) * (level - s0 / TRIALS) / ((s1 - s0) / TRIALS)


def null_seeds(path):
    seeds = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = list(map(int, line.split()))
            require(len(v) == 14, "%s: row of %d fields" % (path, len(v)))
            require(v[0] not in seeds, "%s: seed %d twice" % (path, v[0]))
            require(v[1] == WINDOWS, "%s: seed %d windows %d" % (path, v[0], v[1]))
            require(all(0 <= c <= WINDOWS for c in v[2:]), "%s: seed %d count" % (path, v[0]))
            for first in (2, 6):
                require(v[first] >= v[first + 1] >= v[first + 2] >= v[first + 3],
                        "%s: seed %d exceedances rise with the level" % (path, v[0]))
            seeds[v[0]] = v
    require(sorted(seeds) == list(range(SEED0, SEED0 + TRIALS)), "%s: seed set" % path)
    return [seeds[s] for s in sorted(seeds)]


O = sys.argv[1]
CHAINS = sys.argv[2:] or ["none", "300_2700_150", "300_2700_300"]
admissible = {}
pd90 = {}
for ref in REFERENCES:
    ok = True
    points = []
    print("==== %s%s ====" % (ref, " (descriptive)" if ref == "flat" else ""))
    for chain in CHAINS:
        tag = "%s-%s_" % (ref, chain)
        near_acc, near_where, eps_loud = 0, [], 0.0
        for ch in CHANNELS:
            for pair, extra in (("random", ", random pair"),
                                ("clustered", ", random pair, clustered address"),
                                ("worstpair", ", worst pair")):
                for s in SYNCS:
                    name = "%snear_%s_%s_%s" % (tag, ch, pair, s)
                    path = os.path.join(O, name + ".txt")
                    header(path, ref, chain, "near", ch, s, extra)
                    rows = table(path, GRID_NEAR, True)
                    for snr in GRID_NEAR:
                        x = rows[(snr, RULE)]
                        if s == "genie":
                            require(x["miss"] == 0 and x["eps_max"] >= 0.0, "%s: %g genie" % (name, snr))
                        if x["accept"]:
                            near_acc += x["accept"]
                            near_where.append("%s/%s/%s@%g" % (ch, pair, s, snr))
                        if snr >= LOUD:
                            eps_loud = max(eps_loud, x["eps_max"])
        low, pts = 0, []
        for s in SYNCS:
            for ch in CHANNELS + ("goodworst",):
                name = "%spd_%s_%s" % (tag, ch, s)
                path = os.path.join(O, name + ".txt")
                header(path, ref, chain, "pd", "good" if ch == "goodworst" else ch, s,
                       ", clustered address" if ch == "goodworst" else "")
                grid = GRID_AWGN if ch == "awgn" else GRID_FADE
                rows = table(path, grid + list(CONTROLS), False)
                low += sum(rows[(snr, RULE)]["deaf_low"] for snr in grid + list(CONTROLS))
                c90 = crossing([(snr, rows[(snr, RULE)]["success"]) for snr in grid], 0.90)
                pts.append((ch, s, c90))
        path = os.path.join(O, "%snull.txt" % tag)
        header(path, ref, chain, "null", "awgn", "genie", "")
        seeds = null_seeds(path)
        null_acc = sum(sd[10 + RULES.index(RULE)] for sd in seeds)
        rng = random.Random(20261215)
        excess = []
        for k, alpha in enumerate((1e-1, 1e-2, 1e-3, 1e-4)):
            def rate(sample):
                return sum(sd[2 + k] for sd in sample) / sum(sd[1] for sd in sample)
            boot = sorted(rate([seeds[rng.randrange(len(seeds))] for _ in seeds]) for _ in range(20000))
            lo8 = boot[int(0.05 / 8 * 20000)]
            excess.append("%.0e: %.3e (lower %.3e)%s" % (alpha, rate(seeds), lo8, " EXCESS" if lo8 > alpha else ""))
            if lo8 > alpha:
                ok = False
        if near_acc or null_acc:
            ok = False
        print("chain %s: near glrt acceptances %d%s; null acceptances %d; loud leakage max %.4f%s; "
              "deaf_low %d" % (chain, near_acc, (" at " + ", ".join(near_where)) if near_where else "",
                               null_acc, eps_loud, " (>= 0.1)" if eps_loud >= EPS_BOUND else "", low))
        print("  null template maximum, rate and 0.05/8 lower limit: " + "; ".join(excess))
        print("  90 %% points: " + "  ".join("%s/%s %s" % (ch, s, "unresolved" if c is None else "%.2f" % c)
                                          for ch, s, c in pts))
        points += [c for ch, s, c in pts if s == "genie"]
    admissible[ref] = ok
    pd90[ref] = None if any(c is None for c in points) else sum(points) / len(points)
    print("%s: %s; mean genie 90 %% point %s\n" % (ref, "ADMISSIBLE" if ok else "NOT ADMISSIBLE",
                                                 "unresolved" if pd90[ref] is None else "%.3f dB" % pd90[ref]))

ok = [r for r in CANDIDATES if admissible[r]]
if not ok:
    print("decision: no candidate admissible -> back to Mac")
elif len(ok) == 1:
    print("decision: %s (the only admissible candidate)" % ok[0])
elif any(pd90[r] is None for r in ok):
    print("decision: a 90 % point unresolved -> back to Mac")
else:
    f, l = pd90["fitted"], pd90["local"]
    pick = "fitted" if f <= l + TIE_DB else "local"
    print("decision: %s (mean genie 90 %% points: fitted %.3f, local %.3f; a difference below %g dB "
          "goes to fitted)" % (pick, f, l, TIE_DB))
