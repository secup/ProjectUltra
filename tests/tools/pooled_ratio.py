"""Paired pooled throughput of commands relative to hold, by whole seed."""

from collections import Counter
from fractions import Fraction
import math


# Bound the exact table to the count vectors for ten distinct paired
# outcomes. Larger cells can still fit when outcomes repeat. The full
# acceptance block (1001 through 1400) bounds the exact integer weights.
MAX_TABLE = math.comb(19, 10)
ACCEPTANCE_SEEDS = 1400 - 1001 + 1


def paired_rows(left, right):
    # Put both elapsed times on one integer grid. Preserve the decimal
    # values in calls.csv through the ranking, including ties at parity.
    times = [(Fraction(a["elapsed_s"]), Fraction(b["elapsed_s"])) for a, b in zip(left, right)]
    scale = math.lcm(*(t.denominator for pair in times for t in pair))
    return [(int(a["delivered_bytes"]), int(b["delivered_bytes"]), int(u * scale), int(v * scale))
            for a, b, (u, v) in zip(left, right, times)]


def ratio(totals):
    held, commanded, hold_time, command_time = totals
    if not held:
        return None
    return Fraction(commanded * hold_time, held * command_time)


def enumerate_ratios(types, n):
    # Taking k copies of a row shared by m seeds has C(free,k) * m**k
    # choices. Every ordered draw contributes exactly once.
    counts = Counter()

    def visit(index, free, totals, weight):
        row, multiplicity = types[index]
        last = index + 1 == len(types)
        for k in (free,) if last else range(free + 1):
            mass = weight * math.comb(free, k) * multiplicity ** k
            current = tuple(x + k * y for x, y in zip(totals, row))
            if last or k == free:
                counts[ratio(current)] += mass
            else:
                visit(index + 1, free - k, current, mass)

    visit(0, n, (0, 0, 0, 0), 1)
    return counts


def exact_distribution(rows):
    n = len(rows)
    if n > ACCEPTANCE_SEEDS:
        return None
    failed = sum(a == 0 for a, _, _, _ in rows)
    # If deliveries agree and times are proportional, every defined
    # resample has the same ratio, even for many distinct durations.
    _, _, first_hold, first_commands = rows[0]
    proportional = all(a == b and u * first_commands == v * first_hold for a, b, u, v in rows)
    if failed == n:
        return Counter({None: n ** n})
    if proportional or not any(b for _, b, _, _ in rows):
        value = Fraction(first_hold, first_commands) if proportional else Fraction(0)
        return Counter({None: failed ** n, value: n ** n - failed ** n})
    types = Counter(rows)
    if math.comb(n + len(types) - 1, n) > MAX_TABLE:
        return None
    counts = enumerate_ratios(list(types.items()), n)
    if sum(counts.values()) != n ** n or counts[None] != failed ** n:
        raise ValueError("incorrect paired bootstrap mass")
    return counts


def distribution(rows, draws):
    exact = exact_distribution(rows)
    if exact is not None:
        return exact, "exact"
    columns = tuple(zip(*rows))
    counts = Counter()
    for draw in draws:
        totals = (sum(map(col.__getitem__, draw)) for col in columns)
        counts[ratio(totals)] += 1
    return counts, "splitmix64"


def pooled_ratio(left, right, draws):
    rows = paired_rows(left, right)
    point = ratio(map(sum, zip(*rows)))
    counts, method = distribution(rows, draws)
    total = sum(counts.values())
    undefined = counts.pop(None, 0)
    ordered = sorted(counts.items())

    def rank(k):
        if k <= 0:
            return 0
        for value, weight in ordered:
            if k <= weight:
                return float(value)
            k -= weight
        return math.inf

    # An all-failed hold draw has no ratio. Keep its mass, placing it
    # first for the lower bound and last for the upper bound.
    low = rank((total + 39) // 40 - undefined)
    high = rank((39 * total + 39) // 40)
    return (float(point) if point is not None else None), low, high, method, total, undefined
