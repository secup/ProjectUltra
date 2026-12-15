"""The sweeps' statistics in Python: sweep::crossingDb's mirror (statistics.hpp) and the pinned
whole-seed resampler. crossing_cases.csv pins the crossing in both languages on the same curves."""

import array
import collections
import functools
import math
import os

RESAMPLES = 10000
SPLITMIX_STATE = 68801  # the R1 campaign's pinned start (its seeds run 67801-68800)
MASK_64 = (1 << 64) - 1
CASES = os.path.join(os.path.dirname(os.path.abspath(__file__)), "crossing_cases.csv")


def splitmix64(state):
    """SplitMix64's outputs from `state` (Steele, Lea and Flood 2014, Vigna's reference code)."""
    while True:
        state = (state + 0x9E3779B97F4A7C15) & MASK_64
        z = state
        z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & MASK_64
        z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & MASK_64
        yield z ^ (z >> 31)


@functools.cache
def resample_indices(n):
    """RESAMPLES draws of n seed indices, each an output mod n, read draw by draw from SplitMix64
    at SPLITMIX_STATE: one matrix for every pool, curve and file of n seeds."""
    outputs = splitmix64(SPLITMIX_STATE)
    return [array.array("I", (next(outputs) % n for _ in range(n))) for _ in range(RESAMPLES)]


def nearest_rank(values, q):
    """The smallest of the sorted values that a fraction q of them lie at or below."""
    return values[math.ceil(q * len(values)) - 1]


def nominal_95(values):
    """Two-sided bounds of sorted draws: nearest ranks 250 and 9750 of 10000."""
    return nearest_rank(values, 0.025), nearest_rank(values, 0.975)


def held_logit(failures, frames):
    """A point's FER held half a frame inside 0 and 1, as a log-odds (sweep::crossingDb's)."""
    held = min(max(failures / frames, 0.5 / frames), 1.0 - 0.5 / frames)
    return math.log(held / (1.0 - held))


def crossing(points, fer):
    """sweep::crossingDb (statistics.hpp) on [(snr, failures, frames)] in any order, as a range
    (low, high): one point where the curve first falls to `fer`, else [-inf, lowest] when the
    lowest point is already under it, [highest, +inf] when no point reaches it."""
    points = sorted(points)
    target = math.log(fer / (1.0 - fer))
    for i, (snr, failures, frames) in enumerate(points):
        high = held_logit(failures, frames)
        if high > target:
            continue
        if high == target:
            return snr, snr
        if i == 0:
            return -math.inf, snr
        before, lost, counted = points[i - 1]
        low = held_logit(lost, counted)
        t = (target - low) / (high - low)
        x = before + t * (snr - before)
        return x, x
    return points[-1][0], math.inf


def curve_patterns(seeds, outcomes, snrs):
    """Each seed's losses over both arms and every SNR as a pattern id, and the patterns: a draw's
    failures are its pattern counts weighted by their losses."""
    ids = {}
    per_seed = [ids.setdefault(tuple(not outcomes[x][seed][arm] for arm in (0, 1) for x in snrs),
                               len(ids)) for seed in seeds]
    return per_seed, list(ids)


def arm_ends(counts, patterns, snrs, fer, n):
    """Both arms' F points as ranges, `counts` how often the draw holds each pattern id."""
    width = len(snrs)
    failures = [sum(c * patterns[p][k] for p, c in counts.items()) for k in range(2 * width)]
    return [crossing([(x, failures[arm * width + i], n) for i, x in enumerate(snrs)], fer)
            for arm in (0, 1)]


def adverse(ends):
    """A - B with each open crossing at its end least favourable to B."""
    return ends[0][0] - ends[1][1]


def open_ends(ends):
    return any(low != high for low, high in ends)


class Curve:
    """One curve's two arms: the whole sample and every draw."""

    def __init__(self, seeds, outcomes, snrs, fer):
        per_seed, patterns = curve_patterns(seeds, outcomes, snrs)
        n = len(seeds)
        self.ends = arm_ends(collections.Counter(per_seed), patterns, snrs, fer, n)
        self.draws = [arm_ends(collections.Counter(map(per_seed.__getitem__, row)), patterns, snrs,
                               fer, n) for row in resample_indices(n)]


def read_cases(path=CASES):
    """crossing_cases.csv: (fer, expected, [(snr, failures, frames)]) a curve."""
    cases = []
    with open(path, newline="") as file:
        for line in file:
            if line.startswith("#") or line.startswith("fer,") or not line.strip():
                continue
            fer, expected, points = line.strip().split(",")
            cases.append((float(fer), float(expected), [
                tuple(float(v) if i == 0 else int(v) for i, v in enumerate(p.split(":")))
                for p in points.split()]))
    return cases


def case_holds(fer, expected, points):
    low, high = crossing(points, fer)
    if math.isinf(expected):
        return (low if expected < 0 else high) == expected
    return low == high and abs(low - expected) <= 1e-9


def checks():
    """(ok, what) a check, on constructed values: the resampler, the ranks, the adverse end, the
    crossing's cases and the one-sided bound's convention (Codex on 5e1aca5b)."""
    first = splitmix64(0)
    pinned = splitmix64(SPLITMIX_STATE)
    row = resample_indices(500)[0]
    stream = splitmix64(SPLITMIX_STATE)
    finite = [0.001 * i for i in range(9600)]
    return [
        # SplitMix64's published outputs from state 0, then the pinned stream's first three.
        ([next(first) for _ in range(3)] == [0xE220A8397B1DCDAF, 0x6E789E6AA1B965F4,
                                             0x06C45D188009454F], "SplitMix64 from 0"),
        ([next(pinned) for _ in range(3)] == [5821371728995702397, 8582440617484137552,
                                              5464644026540396892], "SplitMix64 from 68801"),
        (len(resample_indices(500)) == RESAMPLES and len(row) == 500
         and list(row[:3]) == [next(stream) % 500 for _ in range(3)], "a draw's indices"),
        (nominal_95(list(range(10000))) == (249, 9749), "ranks 250 and 9750"),
        # An open crossing at its end least favourable to B: B never down to F against A at 10 is
        # -inf, A above its highest (12) against B at 8 is 12 - 8, A below 6 is -inf.
        (adverse([(10.0, 10.0), (12.0, math.inf)]) == -math.inf
         and adverse([(12.0, math.inf), (8.0, 8.0)]) == 4.0
         and adverse([(-math.inf, 6.0), (8.0, 8.0)]) == -math.inf, "the adverse end"),
        (all(case_holds(*case) for case in read_cases()), "crossing_cases.csv"),
        # 9600 finite draws within 0.1 dB and 400 open above: the bound is finite and within.
        (nearest_rank(sorted([x * 0.1 / 9.6 for x in finite] + [math.inf] * 400), 0.95) <= 0.1,
         "400 of 10000 open: finite and within"),
        (math.isinf(nearest_rank(sorted(finite[:9400] + [math.inf] * 600), 0.95)),
         "600 of 10000 open: unbounded"),
        (nearest_rank(sorted([0.2] * 9500 + [1.0] * 500), 0.95) == 0.2, "the 95 % point's index"),
    ]
