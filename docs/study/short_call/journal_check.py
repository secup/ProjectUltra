"""Plan 2's per-trial leakage check over the near journals (Codex: the table holds only each cell's
maximum). Every near row: chirp heard, the sent word at distance >= 7 from w0, its four energies
finite and non-negative with positive denominators, both ratios equal to their quotients, the genie
timing error within half a sample; and each cell's maximum ratio equals the table's eps_max.
The planned 12 journals, the planned grid, and in each cell exactly the seeds SEED0..SEED0+399.
Usage: python -I journal_check.py <run directory>. Fails closed."""
import math
import os
import sys

SEED0, TRIALS = 58401, 400
GRID_NEAR = [-12.0 + 2 * i for i in range(12)] + [25.0]
NAMES = ["near_%s_%s" % (ch, pair) for ch in ("awgn", "good", "moderate", "poor")
         for pair in ("random", "clustered", "worstpair")]


class Malformed(Exception):
    pass


def require(condition, what):
    if not condition:
        raise Malformed(what)


def table_eps(path):
    eps = {}
    with open(path) as f:
        for line in f:
            if line.startswith("#") or not line.strip():
                continue
            v = line.split()
            if v[1] == "glrt":
                eps[float(v[0])] = float(v[16])
    return eps


O = sys.argv[1]
worst = 0.0
found = sorted(n[:-8] for n in os.listdir(O) if n.startswith("near_") and n.endswith(".journal"))
require(found == sorted(NAMES), "near journals %s, planned %s" % (found, sorted(NAMES)))
for name in NAMES:
    cells = {}
    with open(os.path.join(O, name + ".journal")) as f:
        for line in f:
            if line.startswith("#"):
                continue
            v = line.split()
            require(len(v) == 57, "%s: row of %d fields" % (name, len(v)))
            snr, seed = float(v[1]), int(v[2])
            require(v[0] == "near" and v[4] == "1", "%s: %s not a heard near trial" % (name, seed))
            z, dist, sbin, unc = float(v[46]), int(v[47]), int(v[48]), int(v[49])
            e = [float(x) for x in v[50:56]]
            te = float(v[56])
            require(math.isfinite(z) and z >= 0.0, "%s: %d sent Z" % (name, seed))
            require(7 <= dist <= 13 and 0 <= sbin <= 2 and unc in (0, 1), "%s: %d sent fields" % (name, seed))
            require(all(math.isfinite(x) and x >= 0.0 for x in e), "%s: %d energies" % (name, seed))
            require(e[1] > 0.0 and e[4] > 0.0, "%s: %d zero denominator" % (name, seed))
            require(abs(e[2] - e[0] / e[1]) <= 1e-12 * max(1.0, e[2]) and
                    abs(e[5] - e[3] / e[4]) <= 1e-12 * max(1.0, e[5]), "%s: %d ratio" % (name, seed))
            require(abs(te) <= 0.5, "%s: %d genie timing error %g" % (name, seed, te))
            cell = cells.setdefault(snr, {})
            require(seed not in cell, "%s: %g seed %d twice" % (name, snr, seed))
            cell[seed] = max(e[2], e[5])
    eps = table_eps(os.path.join(O, name + ".txt"))
    require(sorted(cells) == GRID_NEAR, "%s: journal cells differ from the plan" % name)
    require(sorted(eps) == GRID_NEAR, "%s: table cells differ from the plan" % name)
    for snr, ratios in cells.items():
        require(sorted(ratios) == list(range(SEED0, SEED0 + TRIALS)), "%s: %g seed set" % (name, snr))
        top = max(ratios.values())
        require(math.isfinite(top) and top == eps[snr], "%s: %g journal max %r, table %r" %
                (name, snr, top, eps[snr]))
    loud = max(max(r.values()) for s, r in cells.items() if s >= 10.0)
    worst = max(worst, loud)
    print("%-24s rows ok; loud max %.6g" % (name, loud))
print("every near row valid; loud maximum %.6g" % worst)
