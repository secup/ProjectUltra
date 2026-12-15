"""Short-call study analysis, per PLAN.md's declared decision rules (d0de3e19)."""
import os, random, sys
O = sys.argv[1]
RULES = ("decode", "top7", "veto")

def table(name):
    rows = []
    for line in open(os.path.join(O, name + ".txt")):
        if line.startswith("#") or not line.strip(): continue
        f = line.split()
        rows.append(dict(snr=float(f[0]), rule=f[1], trials=int(f[2]), miss=int(f[3]), detect=int(f[4]),
                         accept=int(f[5]), success=int(f[6]), deaf_low=int(f[7]), deaf_high=int(f[8]),
                         inconclusive=int(f[9]), search_loss=int(f[10]), audit_beat=int(f[11]),
                         audit_changed=int(f[12])))
    return rows

def crossing(points):
    """99 % point: success rising through 396/400 on the contiguous grid, linear between the last
    point below and the first at or above; unresolved when none or more than one up-crossing."""
    ups = [i for i in range(len(points)) if points[i][1] >= 396 and (i == 0 or points[i-1][1] < 396)]
    downs = [i for i in range(1, len(points)) if points[i][1] < 396 and points[i-1][1] >= 396]
    if len(ups) != 1 or downs: return "unresolved (%d up, %d down)" % (len(ups), len(downs))
    i = ups[0]
    if i == 0: return "<=%g (first grid point)" % points[0][0]
    (x0, s0), (x1, s1) = points[i-1], points[i]
    p0, p1 = s0 / 400, s1 / 400
    return "%.3f" % (x0 + (x1 - x0) * (0.99 - p0) / (p1 - p0))

print("== near: acceptances (all near acceptances are false) ==")
admissible = {r: True for r in RULES}
for ch in ("awgn", "good", "moderate", "poor"):
    for pair in ("random", "clustered", "worstpair"):
        rows = table("near_%s_%s" % (ch, pair))
        cells = {r: [x for x in rows if x["rule"] == r] for r in RULES}
        line = []
        for r in RULES:
            tot = sum(x["accept"] for x in cells[r]); bad = [x["snr"] for x in cells[r] if x["accept"] > 0]
            if tot: admissible[r] = False
            line.append("%s %d%s" % (r, tot, (" at " + ",".join("%g" % b for b in bad)) if bad else ""))
        print("%-9s %-10s %s" % (ch, pair, " | ".join(line)))

print("\n== pd: unsafe deaf-after class (too low), any cell ==")
pd_runs = [("pd_%s_%s_%s" % (ch, s, n)) for n in ("lead", "known") for s in ("genie", "real")
           for ch in ("awgn", "good", "moderate", "poor", "goodworst")]
low = {r: 0 for r in RULES}; high = {r: 0 for r in RULES}
for run in pd_runs:
    for x in table(run):
        low[x["rule"]] += x["deaf_low"]; high[x["rule"]] += x["deaf_high"]
for r in RULES:
    if low[r]: admissible[r] = False
    print("%s: deaf_low %d, deaf_high %d (over all pd cells)" % (r, low[r], high[r]))

print("\n== null: acceptances under noise, and own-template exceedances against the union bound ==")
for n in ("lead", "known"):
    seeds = []; footer = ""
    for line in open(os.path.join(O, "null_%s.txt" % n)):
        if line.startswith("# sums"): footer = line.strip()
        if line.startswith("#") or not line.strip(): continue
        f = list(map(int, line.split()))
        seeds.append(f)
    acc = [sum(s[10 + k] for s in seeds) for k in range(3)]
    for k, r in enumerate(RULES):
        if acc[k]: admissible[r] = False
    print("%s: %d seeds; accepted decode %d top7 %d veto %d" % (n, len(seeds), *acc))
    rng = random.Random(20261215)
    draws = 20000
    for k, alpha in enumerate((1e-1, 1e-2, 1e-3, 1e-4)):
        rate = lambda sample: sum(s[2 + k] for s in sample) / sum(s[1] for s in sample)
        obs = rate(seeds)
        boot = sorted(rate([seeds[rng.randrange(len(seeds))] for _ in seeds]) for _ in range(draws))
        lo = boot[int(0.0125 * draws)]  # one-sided 0.05 / 4 (the four levels judged together)
        verdict = "EXCESS" if lo > alpha else "within"
        print("  per-candidate %.0e: observed %.3e, whole-seed bootstrap lower (0.05/4) %.3e -> %s"
              % (alpha, obs, lo, verdict))

print("\n== 99 % points (success = address and deaf class; loud controls excluded) ==")
grid_awgn = [-20 + 0.5 * i for i in range(15)]  # -20..-13
grid_fade = [-14 + i for i in range(11)]
for n in ("lead", "known"):
    for s in ("genie", "real"):
        for ch in ("awgn", "good", "moderate", "poor", "goodworst"):
            rows = table("pd_%s_%s_%s" % (ch, s, n))
            grid = grid_awgn if ch == "awgn" else grid_fade
            out = []
            for r in RULES:
                pts = [(x["snr"], x["success"]) for x in rows if x["rule"] == r and x["snr"] in grid]
                assert [p[0] for p in pts] == grid, (ch, s, n, r)
                out.append("%s %s" % (r, crossing(pts)))
            tag = " (PRIMARY)" if (n, s) == ("lead", "genie") and ch in ("awgn", "good") else ""
            print("%-5s %-5s %-9s %s%s" % (n, s, ch, " | ".join(out), tag))
print("\nadmissible (0 near acceptances, 0 unsafe classes, 0 null acceptances):",
      [r for r in RULES if admissible[r]])
