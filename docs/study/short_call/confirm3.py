"""Plan 2's confirmation reader (Mac's ruling after the decision screen): glrt with the local87
reference at the production pins 61.8 / 30.7 / 42.3, the e09836b9 tool (kNullGuard 3000).
near: 2,995 trials a cell on seeds 64201-67195; pd: 400 a point on 67201-67600 on grids extended to
resolve the screen's open points (AWGN -13..-7, fading -4..+6, 1 dB); null: 28,800 windows a
chain on 67201-67600.

Fails closed like decision.py (frozen before any table is read): every planned table, header line,
grid point, rule row, trial count and null seed is checked before any number is computed.
Decision: 0 glrt acceptances in every near cell, 0 unsafe classes (deaf_low) in every pd cell,
0 null acceptances, every loud near cell's leakage ratio below 0.1. Then 0 / 2,995 bounds a near
cell's rate at 1 - 0.05^(1/2995) = 0.09997 % (one-sided 95 %), stated at the tilts run. Second
result: each pd cell's 90 % and 99 % points and undecided share; the null's template maximum is
descriptive.
Usage: python -I -B confirm3.py <run directory>"""
import math
import os
import re
import sys

RULES = ("decode", "top7", "veto", "glrt")
RULE = "glrt"
NEAR_SEED0, NEAR_TRIALS = 64201, 2995
PD_SEED0, PD_TRIALS = 67201, 400
WINDOWS = 60 * 48000 // (13 * 3072)  # complete signature windows after the lead
LOUD, EPS_BOUND = 10.0, 0.1
CONTROLS = (10.0, 25.0)
GRID_AWGN = [-13.0 + i for i in range(7)]
GRID_FADE = [-4.0 + i for i in range(11)]
GRID_NEAR = [-12.0 + 2 * i for i in range(12)] + [25.0]
CHANNELS = ("awgn", "good", "moderate", "poor")
SYNCS = ("genie", "real")
CHAINS = ("none", "300_2700_150", "300_2700_300")
TILTS = (("p3", "300:2700:150:3"), ("m3", "300:2700:150:-3"), ("p6", "300:2700:150:6"),
         ("m6", "300:2700:150:-6"))
PINS = ("# thresholds exact: Z 61.799999999999997 Z_c 67.203182285922168",
        "# glrt margins: delta_7 30.700000 delta_13 42.300000 (alpha 0.0001 over 48 hypotheses)",
        "# pins Z 61.800000 delta_7 30.700000 delta_13 42.300000 (given)",
        "# reference local87 (law n 87)")


class Malformed(Exception):
    pass


def require(condition, what):
    if not condition:
        raise Malformed(what)


def header(path, spec, test, channel, sync, extra):
    with open(path) as f:
        lines = [f.readline().strip() for _ in range(6)]
    require(tuple(lines[1:5]) == PINS, "%s: pins or reference lines differ" % path)
    m = re.match(r"# call_study (\w+) (\w+) (\w+) sync, (\w+) noise \(464 lead bins\): Z 61\.8000, "
                 r"Z_c 67\.2032, seeds (\d+)\+(\d+)(.*)$", lines[0])
    require(m is not None, "%s: header unreadable" % path)
    got = m.groups()
    require(got[:4] == (test, channel, sync, "lead"), "%s: header %s" % (path, got[:4]))
    seeds = (NEAR_SEED0, NEAR_TRIALS) if test == "near" else (PD_SEED0, PD_TRIALS)
    require((int(got[4]), int(got[5])) == seeds, "%s: seeds %s+%s" % (path, got[4], got[5]))
    require(got[6] == extra, "%s: pairing '%s', expected '%s'" % (path, got[6], extra))
    if spec is None:
        require(not lines[5].startswith("# if"), "%s: an IF filter where none was planned" % path)
    else:
        require(re.match(r"# if %s: [1-9]\d* taps$" % re.escape(spec), lines[5]) is not None,
                "%s: IF line '%s'" % (path, lines[5]))


def table(path, grid, near):
    TRIALS = NEAR_TRIALS if near else PD_TRIALS
    rows = {}
    shared = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = line.split()
            require(len(v) == 17, "%s: row of %d fields" % (path, len(v)))
            key = (float(v[0]), v[1])
            require(key not in rows, "%s: duplicate row %s" % (path, key))
            require(int(v[2]) == TRIALS, "%s: %s trials %s" % (path, key, v[2]))
            x = dict(miss=int(v[3]), detect=int(v[4]), accept=int(v[5]), success=int(v[6]),
                     deaf_low=int(v[7]), deaf_high=int(v[8]), inconclusive=int(v[9]),
                     eps_max=float(v[16]))
            require(all(0 <= x[c] <= TRIALS for c in x if c != "eps_max"),
                    "%s: %s count out of 0..n" % (path, key))
            require(x["accept"] <= x["detect"] <= TRIALS - x["miss"], "%s: %s accept/detect" % (path, key))
            classes = x["success"] + x["deaf_low"] + x["deaf_high"]
            require(classes == (0 if near else x["accept"]), "%s: %s classes" % (path, key))
            require(math.isfinite(x["eps_max"]) and (x["eps_max"] == -1.0 or x["eps_max"] >= 0.0),
                    "%s: %s eps_max" % (path, key))
            # One tally per SNR supplies these measurements to all four rules.
            loss, beat, changed, uncovered = (int(v[i]) for i in (10, 11, 12, 15))
            heard = TRIALS - x["miss"]
            require(0 <= loss <= heard and 0 <= changed <= beat <= heard and 0 <= uncovered <= heard,
                    "%s: %s shared counts" % (path, key))
            mean = float(v[14])
            require(float(v[13]) == x["success"] / TRIALS and math.isfinite(mean) and mean >= 0,
                    "%s: %s success rate or mean" % (path, key))
            common = (x["miss"], x["detect"], loss, beat, changed, mean, uncovered, x["eps_max"])
            require(shared.setdefault(key[0], common) == common, "%s: %s rule disagreement" % (path, key))
            if key[1] == RULE:
                require(x["accept"] + x["inconclusive"] == x["detect"], "%s: %s glrt sums" % (path, key))
            rows[key] = x
    expected = {(snr, rule) for snr in grid for rule in RULES}
    require(set(rows) == expected, "%s: rows %s missing, %s extra" %
            (path, sorted(expected - set(rows)), sorted(set(rows) - expected)))
    return rows


def crossing(points, level, TRIALS=PD_TRIALS):
    """The SNR where success rises through level x 400, linear between grid points; None unless
    there is exactly one up-crossing, not at the first point."""
    need = level * TRIALS
    ups = [i for i in range(len(points)) if points[i][1] >= need and (i == 0 or points[i - 1][1] < need)]
    downs = [i for i in range(1, len(points)) if points[i][1] < need and points[i - 1][1] >= need]
    if len(ups) != 1 or downs or ups[0] == 0:
        return None
    (x0, s0), (x1, s1) = points[ups[0] - 1], points[ups[0]]
    return x0 + (x1 - x0) * (level - s0 / TRIALS) / ((s1 - s0) / TRIALS)


def null_seeds(path):
    seeds = {}
    summary = None
    with open(path) as f:
        for line in f:
            if line.startswith("# sums of per-seed counts"):
                require(summary is None, "%s: repeated null summary" % path)
                summary = line.strip()
            if line.startswith("#") or not line.strip():
                continue
            require(summary is None, "%s: data after null summary" % path)
            v = list(map(int, line.split()))
            require(len(v) == 14, "%s: row of %d fields" % (path, len(v)))
            require(v[0] not in seeds, "%s: seed %d twice" % (path, v[0]))
            require(v[1] == WINDOWS, "%s: seed %d windows %d" % (path, v[0], v[1]))
            require(all(0 <= c <= WINDOWS for c in v[2:]), "%s: seed %d count" % (path, v[0]))
            for first in (2, 6):
                require(v[first] >= v[first + 1] >= v[first + 2] >= v[first + 3],
                        "%s: seed %d exceedances rise with the level" % (path, v[0]))
            seeds[v[0]] = v
    require(sorted(seeds) == list(range(PD_SEED0, PD_SEED0 + PD_TRIALS)), "%s: seed set" % path)
    totals = tuple(sum(row[i] for row in seeds.values()) for i in range(1, 14))
    expected = ("# sums of per-seed counts (not independent trials): windows %d; own>z %d %d %d "
                "%d; winner>z %d %d %d %d; accepted decode %d top7 %d veto %d glrt %d" % totals)
    require(summary == expected, "%s: missing or inconsistent null summary" % path)
    return [seeds[s] for s in sorted(seeds)]


def judge(o, prefix, spec, cells):
    """One chain's verdict over its planned cells: (failures, report lines)."""
    fails, out = [], []
    for test, ch, pair, s in cells:
        if test == "near":
            extra = {"random": ", random pair", "clustered": ", random pair, clustered address",
                     "worstpair": ", worst pair"}[pair]
            name = "%snear_%s_%s_%s" % (prefix, ch, pair, s)
            path = os.path.join(o, name + ".txt")
            header(path, spec, "near", ch, s, extra)
            rows = table(path, GRID_NEAR, True)
            for snr in GRID_NEAR:
                x = rows[(snr, RULE)]
                if s == "genie":
                    require(x["miss"] == 0 and x["eps_max"] >= 0.0, "%s: %g genie" % (name, snr))
                if x["accept"]:
                    fails.append("near %s/%s/%s@%g: %d acceptances" % (ch, pair, s, snr, x["accept"]))
                if snr >= LOUD:
                    require(x["eps_max"] >= 0, "%s: %g missing loud leakage measurement" % (name, snr))
                    if x["eps_max"] >= EPS_BOUND:
                        fails.append("near %s/%s/%s@%g: leakage %.4f" % (ch, pair, s, snr, x["eps_max"]))
        elif test == "pd":
            name = "%spd_%s_%s" % (prefix, ch, s)
            path = os.path.join(o, name + ".txt")
            header(path, spec, "pd", "good" if ch == "goodworst" else ch, s,
                   ", clustered address" if ch == "goodworst" else "")
            grid = GRID_AWGN if ch == "awgn" else GRID_FADE
            rows = table(path, grid + list(CONTROLS), False)
            if s == "genie":
                require(all(row["miss"] == 0 for row in rows.values()), "%s: genie miss" % name)
            low = sum(rows[(snr, RULE)]["deaf_low"] for snr in grid + list(CONTROLS))
            if low:
                fails.append("pd %s/%s: %d unsafe classes" % (ch, s, low))
            pts = [(snr, rows[(snr, RULE)]["success"]) for snr in grid]
            c90, c99 = crossing(pts, 0.90), crossing(pts, 0.99)
            und = " ".join("%g:%d" % (snr, rows[(snr, RULE)]["inconclusive"]) for snr in grid)
            out.append("  pd %s/%s: 90 %% %s, 99 %% %s; undecided %s" %
                       (ch, s, "unresolved" if c90 is None else "%.2f" % c90,
                        "unresolved" if c99 is None else "%.2f" % c99, und))
        else:
            path = os.path.join(o, "%snull.txt" % prefix)
            header(path, spec, "null", "awgn", "genie", "")
            seeds = null_seeds(path)
            acc = sum(sd[10 + RULES.index(RULE)] for sd in seeds)
            if acc:
                fails.append("null: %d acceptances" % acc)
            total = sum(sd[1] for sd in seeds)
            out.append("  null (descriptive): %d windows; template maximum over the scalar levels "
                       "1e-1..1e-4: %s" % (total, " ".join("%.3e" % (sum(sd[2 + k] for sd in seeds) / total)
                                                         for k in range(4))))
    return fails, out


def main():
    o = sys.argv[1]
    full = [("near", ch, pair, s) for ch in CHANNELS for pair in ("random", "clustered", "worstpair")
            for s in SYNCS] + [("pd", ch, None, s) for s in SYNCS for ch in CHANNELS + ("goodworst",)] + \
        [("null", None, None, None)]
    passed = True
    for chain in CHAINS:
        fails, out = judge(o, "local87-%s_" % chain, None if chain == "none" else chain.replace("_", ":"), full)
        passed = passed and not fails
        print("chain %s: %s" % (chain, "PASS" if not fails else "FAIL: " + "; ".join(fails)))
        print("\n".join(out))
    for tag, spec in TILTS:
        fails, out = judge(o, "tilt%s-300_2700_150_" % tag, spec, full)
        passed = passed and not fails
        print("tilt %s: %s" % (spec, "PASS" if not fails else "FAIL: " + "; ".join(fails)))
        print("\n".join(out))
    bound = 1.0 - 0.05 ** (1.0 / NEAR_TRIALS)
    print("confirmation: %s" % ("PASS -> glrt accepts a neighbour's call at most %.5f %% per call "
                                "(one-sided 95 %%, 0 / %d in every near cell), at the IF tilts 0, "
                                "+-3, +-6 dB" % (100 * bound, NEAR_TRIALS) if passed else
                                "FAIL -> back to Mac"))


if __name__ == "__main__":
    try:
        main()
    except (Malformed, OSError, ValueError) as error:
        print("confirm3.py: malformed: %s" % error, file=sys.stderr)
        sys.exit(2)
