"""Plan 2's confirmation reader (Mac's seeds 58801-61795, 2,995 trials per near cell, the screened
binary). Decision: 0 glrt acceptances in every near cell; then 0 / 2,995 bounds a cell's rate at
1 - 0.05^(1/2995) = 0.09997 % (one-sided 95 %). Fails closed on the planned files, headers, grid,
rows, identities, and every journal row's seed set and leakage fields, as analyse2.py and
journal_check.py. Usage: python -I confirm.py <run directory>."""
import math
import os
import re
import sys

SEED0, TRIALS = 58801, 2995
RULES = ("decode", "top7", "veto", "glrt")
GRID_NEAR = [-12.0 + 2 * i for i in range(12)] + [25.0]
PAIRS = (("random", ", random pair"), ("clustered", ", random pair, clustered address"),
         ("worstpair", ", worst pair"))
CHANNELS = ("awgn", "good", "moderate", "poor")
THRESHOLDS = "# thresholds exact: Z 44.68151389912353 Z_c 55.422364074437212"
MARGINS = "# glrt margins: delta_7 21.565239 delta_13 27.253776 (alpha 0.0001 over 48 hypotheses)"


class Malformed(Exception):
    pass


def require(condition, what):
    if not condition:
        raise Malformed(what)


def table(path, channel, extra):
    with open(path) as f:
        lines = f.read().splitlines()
    m = re.match(r"# call_study near (\w+) genie sync, lead noise \(\d+ lead bins\): Z [\d.]+, "
                 r"Z_c [\d.]+, seeds (\d+)\+(\d+)(.*)$", lines[0])
    require(m is not None and m.group(1) == channel and (int(m.group(2)), int(m.group(3))) ==
            (SEED0, TRIALS) and m.group(4) == extra, "%s: header" % path)
    require(lines[1] == THRESHOLDS and lines[2] == MARGINS, "%s: thresholds or margins" % path)
    rows = {}
    for line in lines:
        if line.startswith("#") or not line.strip():
            continue
        v = line.split()
        require(len(v) == 17, "%s: row of %d fields" % (path, len(v)))
        key = (float(v[0]), v[1])
        require(key not in rows, "%s: duplicate %s" % (path, key))
        n, miss, detect, accept = int(v[2]), int(v[3]), int(v[4]), int(v[5])
        success, low, high, inconc, unc = int(v[6]), int(v[7]), int(v[8]), int(v[9]), int(v[15])
        eps = float(v[16])
        require(n == TRIALS and miss == 0, "%s: %s trials or misses" % (path, key))
        require(all(0 <= c <= TRIALS for c in (detect, accept, inconc, unc)), "%s: %s range" % (path, key))
        require(accept <= detect and success + low + high == 0, "%s: %s identities" % (path, key))
        if key[1] == "glrt":
            require(accept + inconc == detect, "%s: %s glrt accept + undecided != detect" % (path, key))
        require(math.isfinite(eps) and eps >= 0.0, "%s: %s eps" % (path, key))
        rows[key] = dict(accept=accept, detect=detect, undecided=inconc, uncovered=unc, eps=eps)
    require(set(rows) == {(s, r) for s in GRID_NEAR for r in RULES}, "%s: rows" % path)
    return rows


def journal(path, rows):
    cells = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#"):
                continue
            v = line.split()
            require(len(v) == 57 and v[0] == "near" and v[4] == "1", "%s: row" % path)
            snr, seed = float(v[1]), int(v[2])
            z, dist, sbin, unc = float(v[46]), int(v[47]), int(v[48]), int(v[49])
            e = [float(x) for x in v[50:56]]
            require(math.isfinite(z) and z >= 0.0 and 7 <= dist <= 13 and 0 <= sbin <= 2 and unc in (0, 1),
                    "%s: %d sent fields" % (path, seed))
            require(all(math.isfinite(x) and x >= 0.0 for x in e) and e[1] > 0.0 and e[4] > 0.0,
                    "%s: %d energies" % (path, seed))
            require(abs(e[2] - e[0] / e[1]) <= 1e-12 * max(1.0, e[2]) and
                    abs(e[5] - e[3] / e[4]) <= 1e-12 * max(1.0, e[5]), "%s: %d ratio" % (path, seed))
            require(abs(float(v[56])) <= 0.5, "%s: %d timing" % (path, seed))
            require(int(v[43]) == 0, "%s: %d glrt accepted" % (path, seed))  # the decision, per row
            cell = cells.setdefault(snr, {})
            require(seed not in cell, "%s: %g seed %d twice" % (path, snr, seed))
            cell[seed] = max(e[2], e[5])
    require(sorted(cells) == GRID_NEAR, "%s: cells" % path)
    for snr, c in cells.items():
        require(sorted(c) == list(range(SEED0, SEED0 + TRIALS)), "%s: %g seed set" % (path, snr))
        require(max(c.values()) == rows[(snr, "glrt")]["eps"], "%s: %g eps max" % (path, snr))
    return max(max(c.values()) for s, c in cells.items() if s >= 10.0)


O = sys.argv[1]
names = sorted(n for n in os.listdir(O) if n.startswith("near_") and n.endswith(".txt"))
planned = sorted("near_%s_%s.txt" % (ch, p) for ch in CHANNELS for p, _ in PAIRS)
require(names == planned, "tables %s" % names)
total = cells = 0
worst = 0.0
for ch in CHANNELS:
    for pair, extra in PAIRS:
        name = "near_%s_%s" % (ch, pair)
        rows = table(os.path.join(O, name + ".txt"), ch, extra)
        loud = journal(os.path.join(O, name + ".journal"), rows)
        worst = max(worst, loud)
        g = [rows[(s, "glrt")] for s in GRID_NEAR]
        acc = sum(x["accept"] for x in g)
        total += acc
        cells += len(GRID_NEAR)
        others = " ".join("%s %d" % (r, sum(rows[(s, r)]["accept"] for s in GRID_NEAR))
                          for r in RULES if r != "glrt")
        print("%-9s %-10s glrt %d; undecided %d; uncovered %d; loud eps max %.6g | %s" %
              (ch, pair, acc, sum(x["undecided"] for x in g), sum(x["uncovered"] for x in g), loud, others))
bound = 1 - 0.05 ** (1 / TRIALS)
print("cells %d x %d trials: glrt acceptances %d; loud leakage max %.6g (bound 0.1)" % (cells, TRIALS, total, worst))
print("CONFIRMED: every cell 0 / %d, each cell's rate <= %.5f %% (one-sided 95 %%)" % (TRIALS, 100 * bound)
      if total == 0 and worst < 0.1 else "NOT CONFIRMED")
