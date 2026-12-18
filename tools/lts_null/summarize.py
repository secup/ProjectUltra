#!/usr/bin/env python3
"""lts_null's report (docs/study/s7_structure/README.md, False candidates).

Per geometry, scene, width and budget: the windows with any crossing, retained
peak and read, with exact (Clopper-Pearson) 95 % intervals over windows, and the mean counts per
window with 95 % intervals from resamples of windows. Never an interval over starts: neighbouring
starts are correlated. Only registered, complete white noise is judged. The claim that the
probability of a window charging a false read is within the registered budget
is rejected at the smallest count of windows with a read whose binomial tail under the claim is at
most 2.5 % (per geometry; 5 % for the two, Bonferroni).

usage: summarize.py TABLE.csv ... [--registered FIRST-LAST:WINDOWS:STARTS:BUDGET] [--resamples N]
"""

import argparse
import csv
import math
import random
import re
import sys
from collections import Counter, defaultdict
from typing import NamedTuple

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
        if mid == lo or mid == hi:
            break
        if (f(mid) < target) == rising:
            lo = mid
        else:
            hi = mid
    return (lo + hi) / 2


def clopper_pearson(k, n, level=0.95):
    a = (1 - level) / 2
    if k == 0:
        return 0.0, -math.expm1(math.log(a) / n)
    if k == n:
        return a ** (1 / n), 1.0
    low = solve(lambda p: tail_at_least(k, n, p), a, True)
    high = solve(lambda p: 1 - tail_at_least(k + 1, n, p), a, False)
    return low, high


def binomial(n, p, rng):
    """Count successes in n trials by jumping over failures, using the rarer outcome."""
    if p == 0 or n == 0:
        return 0
    if p == 1:
        return n
    if p > 0.5:
        return n - binomial(n, 1 - p, rng)
    log_failure = math.log1p(-p)
    successes = 0
    while n > 0:
        # P(wait > k) = (1 - p)^k. One minus random() lies in (0, 1].
        n -= math.floor(math.log(1 - rng.random()) / log_failure) + 1
        if n >= 0:
            successes += 1
    return successes


def resampled_total(histogram, n, rng):
    """One multinomial draw. Keep the remaining histogram mass in integer counts."""
    mass, left, total = n, n, 0
    for value, count in histogram:
        drawn = binomial(left, count / mass, rng)
        total += value * drawn
        left -= drawn
        mass -= count
    return total


def resampled_mean(values, resamples, rng, level=0.95):
    """The mean per window with its interval from resamples of windows: each resample draws as many
    windows as there are, with replacement (a multinomial over the windows' distinct values)."""
    n = len(values)
    histogram = sorted(Counter(values).items())
    means = [resampled_total(histogram, n, rng) / n for _ in range(resamples)]
    means.sort()
    a = (1 - level) / 2
    high = min(resamples - 1, int((1 - a) * resamples))
    return sum(values) / n, means[int(a * resamples)], means[high]


class Registration(NamedTuple):
    first: int
    last: int
    windows: int
    starts: int
    budget: float


def registration(text):
    match = re.fullmatch(r"(\d+)-(\d+):(\d+):(\d+):([^:]+)", text)
    if not match:
        raise ValueError("expected FIRST-LAST:WINDOWS:STARTS:BUDGET")
    first, last, windows, starts = map(int, match.groups()[:4])
    budget = float(match[5])
    if first > last or windows < 1 or starts < 1 or not 0 < budget < 1:
        raise ValueError("invalid registration")
    return Registration(first, last, windows, starts, budget)


def read_tables(paths):
    windows = defaultdict(dict)
    thresholds = defaultdict(set)
    for path in paths:
        with open(path, newline="") as handle:
            table = csv.DictReader(handle)
            required = {"geometry", "scene", "seed", "window", "starts", "false_per_window",
                        "threshold", *COUNTS}
            if not required.issubset(table.fieldnames or ()):
                raise ValueError(f"{path}: missing window or configuration columns")
            for row in table:
                starts, budget = int(row["starts"]), float(row["false_per_window"])
                key = (row["geometry"], row["scene"], starts, budget)
                index = (int(row["seed"]), int(row["window"]))
                counts = tuple(int(row[c]) for c in COUNTS)
                threshold = float(row["threshold"])
                # pairThreshold searches the sum of two normalized statistics.
                if starts < 1 or not 0 < budget < 1 or not 0 < threshold <= 2:
                    raise ValueError(f"{path}: invalid configuration")
                if min(*index, *counts) < 0:
                    raise ValueError(f"{path}: negative index or count")
                if index in windows[key]:
                    raise ValueError(f"{key}: a window appears twice at {index}")
                windows[key][index] = counts
                thresholds[key].add(threshold)
    if not windows:
        raise ValueError("no windows")
    return windows, thresholds


def reason(key, windows, thresholds, plan):
    """Why this group cannot supply a verdict, or None for a complete registered set."""
    geometry, scene, starts, budget = key
    if scene != "white":
        return "only white noise is judged"
    if geometry not in ("wide", "narrow"):
        return "unregistered geometry"
    if plan is None:
        return "not registered"
    peers = [k for k in windows if k[:2] == (geometry, scene)]
    if any(k[2] != starts for k in peers):
        return "mixed starts"
    if any(k[3] != budget for k in peers):
        return "mixed budgets"
    if starts != plan.starts or budget != plan.budget:
        return "starts or budget differ from registration"
    if len(thresholds[key]) != 1:
        return "mixed thresholds"
    # Distinct index pairs inside the rectangle cover it exactly when the counts match.
    if any(not plan.first <= s <= plan.last or w >= plan.windows for s, w in windows[key]):
        return "seed or window outside registration"
    missing = (plan.last - plan.first + 1) * plan.windows - len(windows[key])
    if missing:
        unit = "window" if missing == 1 else "windows"
        return f"incomplete: {missing} {unit} missing"
    return None


def describe(rows, resamples, out):
    rng = random.Random(0)
    n = len(rows)
    for i, name in enumerate(COUNTS):
        values = [row[i] for row in rows.values()]
        k = sum(1 for v in values if v > 0)
        low, high = clopper_pearson(k, n)
        mean, mlow, mhigh = resampled_mean(values, resamples, rng)
        out.write(f"  windows with {name}: {k}/{n} = {k / n:.6f} [{low:.6f}, {high:.6f}]; "
                  f"mean per window {mean:.6f} [{mlow:.6f}, {mhigh:.6f}]\n")


def report(paths, resamples, out, registered=None):
    windows, thresholds = read_tables(paths)
    for key, rows in sorted(windows.items()):
        geometry, scene, starts, budget = key
        n = len(rows)
        threshold = ",".join(str(t) for t in sorted(thresholds[key]))
        out.write(f"{geometry} {scene}: {n} windows, threshold {threshold}, "
                  f"starts {starts}, budget {budget}\n")
        describe(rows, resamples, out)
        why = reason(key, windows, thresholds, registered)
        if why:
            out.write(f"  descriptive only: {why}\n")
            continue
        reads = sum(row[2] > 0 for row in rows.values())
        cut = rejection_count(n, budget)
        verdict = "REJECTED" if rejected(reads, n, budget) else "not rejected"
        out.write(f"  claim P(read) <= {budget}: {reads} windows with a read, rejected at "
                  f"{cut} or more (tail {tail_at_least(cut, n, budget):.4f}): {verdict}\n")


def main(argv):
    parser = argparse.ArgumentParser(description="lts_null's report")
    parser.add_argument("tables", nargs="+")
    parser.add_argument("--resamples", type=int, default=10000)
    parser.add_argument("--registered", type=registration, metavar="FIRST-LAST:WINDOWS:STARTS:BUDGET")
    args = parser.parse_args(argv)
    if args.resamples < 1:
        parser.error("--resamples must be positive")
    try:
        report(args.tables, args.resamples, sys.stdout, args.registered)
    except (OSError, ValueError, TypeError) as error:
        parser.error(str(error))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
