#!/usr/bin/env python3
"""lts_null's report (docs/study/s7_structure/README.md, False candidates).

Per geometry and scene, from lts_null's per-window tables: the windows with any crossing, retained
peak and read, with exact (Clopper-Pearson) 95 % intervals over windows, and the mean counts per
window with 95 % intervals from resamples of windows. Never an interval over starts: neighbouring
starts are correlated. White noise is judged: the claim P(a window charges a false read) <= 1e-3
is rejected at the smallest count of windows with a read whose binomial tail under the claim is at
most 2.5 % (per geometry; 5 % for the two, Bonferroni).

usage: summarize.py TABLE.csv [TABLE.csv ...] [--resamples 10000]
"""

import argparse
import csv
import math
import random
import sys
from collections import Counter, defaultdict

CLAIM = 1e-3  # the union bound's budget per window
ALPHA = 0.025  # one-sided, per geometry
COUNTS = ("crossings", "retained", "reads")


def log_pmf(k, n, p):
    if p <= 0.0:
        return 0.0 if k == 0 else -math.inf
    if p >= 1.0:
        return 0.0 if k == n else -math.inf
    return (math.lgamma(n + 1) - math.lgamma(k + 1) - math.lgamma(n - k + 1) + k * math.log(p)
            + (n - k) * math.log1p(-p))


def tail_at_least(k, n, p):
    """P(X >= k) for X ~ Binomial(n, p), summed from whichever end is shorter."""
    if k <= 0:
        return 1.0
    if k > n:
        return 0.0
    if k > n * p:
        return min(1.0, math.fsum(math.exp(log_pmf(j, n, p)) for j in range(k, n + 1)))
    return max(0.0, 1.0 - math.fsum(math.exp(log_pmf(j, n, p)) for j in range(0, k)))


def rejection_count(n, p=CLAIM, alpha=ALPHA):
    """The smallest k with P(X >= k) <= alpha under the claim."""
    k = max(1, int(n * p))
    while tail_at_least(k, n, p) > alpha:
        k += 1
    return k


def rejected(reads, n, p=CLAIM, alpha=ALPHA):
    """The registered decision: the claim falls when the windows with a read reach the count."""
    return reads >= rejection_count(n, p, alpha)


def solve(f, target, rising):
    """The p in [0, 1] where the monotone f(p) meets target, by bisection."""
    lo, hi = 0.0, 1.0
    for _ in range(200):
        mid = (lo + hi) / 2
        if (f(mid) < target) == rising:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def clopper_pearson(k, n, level=0.95):
    a = (1 - level) / 2
    low = 0.0 if k == 0 else solve(lambda p: tail_at_least(k, n, p), a, True)
    high = 1.0 if k == n else solve(lambda p: 1 - tail_at_least(k + 1, n, p), a, False)
    return low, high


def resampled_mean(values, resamples, rng, level=0.95):
    """The mean per window with its interval from resamples of windows: each resample draws as many
    windows as there are, with replacement (a multinomial over the windows' distinct values)."""
    n = len(values)
    histogram = sorted(Counter(values).items())
    means = []
    for _ in range(resamples):
        left, mass, total = n, 1.0, 0
        for value, count in histogram:
            share = count / n
            drawn = left if mass <= share else rng.binomialvariate(left, share / mass)
            total += value * drawn
            left -= drawn
            mass -= share
        means.append(total / n)
    means.sort()
    a = (1 - level) / 2
    high = min(resamples - 1, int((1 - a) * resamples))
    return sum(values) / n, means[int(a * resamples)], means[high]


def read_tables(paths):
    windows = defaultdict(list)
    thresholds = defaultdict(set)
    for path in paths:
        with open(path, newline="") as handle:
            for row in csv.DictReader(handle):
                key = (row["geometry"], row["scene"])
                windows[key].append((int(row["seed"]), int(row["window"]),
                                     *(int(row[c]) for c in COUNTS)))
                thresholds[key].add(row["threshold"])
    return windows, thresholds


def report(paths, resamples, out):
    windows, thresholds = read_tables(paths)
    rng = random.Random(0)
    for (geometry, scene), rows in sorted(windows.items()):
        if len({(seed, w) for seed, w, *_ in rows}) != len(rows):
            raise ValueError(f"{geometry} {scene}: a window appears twice")
        n = len(rows)
        threshold = ",".join(sorted(thresholds[(geometry, scene)]))
        out.write(f"{geometry} {scene}: {n} windows, threshold {threshold}\n")
        for i, name in enumerate(COUNTS):
            values = [row[2 + i] for row in rows]
            k = sum(1 for v in values if v > 0)
            low, high = clopper_pearson(k, n)
            mean, mlow, mhigh = resampled_mean(values, resamples, rng)
            out.write(f"  windows with {name}: {k}/{n} = {k / n:.6f} [{low:.6f}, {high:.6f}]; "
                      f"mean per window {mean:.6f} [{mlow:.6f}, {mhigh:.6f}]\n")
        if scene == "white":
            reads = sum(1 for row in rows if row[4] > 0)
            cut = rejection_count(n)
            verdict = "REJECTED" if rejected(reads, n) else "not rejected"
            out.write(f"  claim P(read) <= {CLAIM:g}: {reads} windows with a read, rejected at "
                      f"{cut} or more (tail {tail_at_least(cut, n, CLAIM):.4f}): {verdict}\n")


def main(argv):
    parser = argparse.ArgumentParser(description="lts_null's report")
    parser.add_argument("tables", nargs="+")
    parser.add_argument("--resamples", type=int, default=10000)
    args = parser.parse_args(argv)
    if args.resamples < 1:
        parser.error("--resamples must be positive")
    report(args.tables, args.resamples, sys.stdout)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
