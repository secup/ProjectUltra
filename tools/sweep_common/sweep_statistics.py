"""The sweeps' statistics in Python: sweep::crossingDb's mirror (statistics.hpp) and the pinned
whole-seed resampler. crossing_cases.csv pins the crossing in both languages on the same curves."""

import array
import collections
import functools
import math
import os
from fractions import Fraction
from statistics import NormalDist, fmean
from typing import NamedTuple, Union

RESAMPLES = 10000
SPLITMIX_STATE = 68801  # the default start, the R1 campaign's (its seeds run 67801-68800)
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


def state_of(text):
    """A SplitMix64 state written as a decimal integer (0 to 2^64 - 1), else None."""
    if not text.isdecimal() or int(text) > MASK_64:
        return None
    return int(text)


def _index_rows(n, state, draws):
    """Draw whole seeds in order, streaming rows for cells whose indices are only used once."""
    outputs = splitmix64(state)
    for _ in range(draws):
        yield array.array("I", (next(outputs) % n for _ in range(n)))


@functools.cache
def resample_indices(n, state=SPLITMIX_STATE):
    """RESAMPLES draws of n seed indices, each an output mod n, read draw by draw from SplitMix64
    at `state`: one matrix for every pool, curve and file of n seeds."""
    return list(_index_rows(n, state, RESAMPLES))


def nearest_rank(values, q):
    """The smallest of the sorted values that a fraction q of them lie at or below."""
    return values[math.ceil(q * len(values)) - 1]


def nominal_95(values):
    """Two-sided bounds of sorted draws: nearest ranks 250 and 9750 of 10000."""
    return nearest_rank(values, 0.025), nearest_rank(values, 0.975)


def _binomial_cdf(k, n, p):
    """P(X <= k) for 0 <= k < n and 0 < p < 1. Sum outwards from k in the smaller tail."""
    complement = k >= n * p
    if complement:
        k, p = n - k - 1, 1 - p
        if p == 1:
            return 1.0
    log_count = math.lgamma(n + 1) - math.lgamma(k + 1) - math.lgamma(n - k + 1)
    term = math.exp(log_count + k * math.log(p) + (n - k) * math.log1p(-p))
    total = term
    while k:
        term *= k * (1 - p) / ((n - k + 1) * p)
        if total + term == total:
            break
        total += term
        k -= 1
    return 1 - total if complement else total


def _check_counts(counts, confidence):
    if any(type(k) is not int or k < 0 for k in counts) or not sum(counts):
        raise ValueError("expected nonnegative integer counts with a positive total")
    if not 0 < confidence < 1:
        raise ValueError("confidence must lie between zero and one")


def _binomial_upper(k, n, confidence):
    """Solve P(X <= k) = 1 - confidence. At zero events invert (1 - p)^n directly."""
    if k == n:
        return 1.0
    if k == 0:
        return -math.expm1(math.log1p(-confidence) / n)
    low, high = 0.0, 1.0
    while True:
        p = (low + high) / 2
        if p == low or p == high:
            return high
        if _binomial_cdf(k, n, p) > 1 - confidence:
            low = p
        else:
            high = p


def _check_binomial(k, n, confidence):
    _check_counts((k, n), confidence)
    if k > n:
        raise ValueError("more successes than trials")


def clopper_pearson_upper(k, n, confidence=0.95):
    """Exact one-sided upper probability limit for k successes in n independent trials."""
    _check_binomial(k, n, confidence)
    return _binomial_upper(k, n, confidence)


def clopper_pearson_lower(k, n, confidence=0.95):
    """Exact one-sided lower limit by exchanging successes and failures."""
    _check_binomial(k, n, confidence)
    return 1 - _binomial_upper(n - k, n, confidence)


def paired_interval(only_a, only_b, n):
    """A - B's decode-rate difference over n independent pairs, only_a and only_b the discordant
    ones: its 95 % normal interval."""
    se = math.sqrt(max(0.0, only_a + only_b - (only_a - only_b) ** 2 / n)) / n
    diff = (only_a - only_b) / n
    return diff - 1.96 * se, diff + 1.96 * se


def _paired_variance(plus, minus, total, delta):
    """Variance of a signed pair (+1, 0, -1) at the constrained likelihood maximum."""
    if delta < 0:
        plus, minus, delta = minus, plus, -delta
    # For delta >= 0 write the two discordant probabilities as delta + s/2
    # and s/2. The remaining probability is 1 - delta - s. Differentiating
    # the multinomial log likelihood gives n*s*s - a*s - b = 0. Its larger
    # root includes the boundary where one discordant probability is zero.
    a = plus + minus + delta * (plus - minus - 2 * total)
    b = 2 * minus * delta * (1 - delta)
    root = math.sqrt(a * a + 4 * total * b)
    # Rationalize the numerator when subtraction would lose the small root.
    s = (a + root) / (2 * total) if a >= 0 else 2 * b / (root - a)
    return s + delta * (1 - delta)


def tango_paired_upper(both, only_first, only_second, neither, confidence=0.95):
    """One-sided upper score limit for P(first) - P(second), including all concordant pairs.
    Tango (1998), section 4: take the upper end at two-sided coverage 2 * confidence - 1.
    Always compare the limits before rounding."""
    counts = both, only_first, only_second, neither
    _check_counts(counts, confidence)
    if confidence <= 0.5:
        raise ValueError("a one-sided upper score limit needs confidence above 0.5")
    z = NormalDist().inv_cdf(confidence)
    n = sum(counts)
    observed = (only_first - only_second) / n
    low, high = observed, 1.0
    # Invert the score above the observed difference without dividing by zero at the endpoints.
    while True:
        mid = (low + high) / 2
        if mid == low or mid == high:
            return high
        if n * (mid - observed) ** 2 > z * z * _paired_variance(only_first, only_second, n, mid):
            high = mid
        else:
            low = mid


def seed_blocks(blocks, state=SPLITMIX_STATE):
    """{seed: (A only minus B only, frames)}: the decode-rate difference's two-sided bounds over the
    draws of whole seeds from `state`, the ratio of the sums each time."""
    seeds = sorted(blocks)
    diffs = []
    for row in resample_indices(len(seeds), state):
        d = n = 0
        for index in row:
            bd, bn = blocks[seeds[index]]
            d += bd
            n += bn
        diffs.append(d / n)
    diffs.sort()
    return nominal_95(diffs)


class PairedMean(NamedTuple):
    estimate: Union[float, Fraction]
    low_025: Union[float, Fraction]
    high_975: Union[float, Fraction]
    upper_95: Union[float, Fraction]


def stratified_paired_interval(cells, state, draws=RESAMPLES):
    """Mean of cell means, its central 95 % bootstrap interval and one-sided 95 % upper limit.
    One paired difference per whole seed. Give cells in fixed order, seeds in fixed order within
    each. Successive SplitMix64 outputs from state start each cell's own stream. A table of
    Fractions gives exact means and bounds, including when opposite differences cancel."""
    if not cells or any(not cell or not all(map(math.isfinite, cell)) for cell in cells):
        raise ValueError("expected nonempty cells of finite paired differences")
    if type(state) is not int or not 0 <= state <= MASK_64:
        raise ValueError("expected an unsigned 64-bit state")
    if type(draws) is not int or draws < 1:
        raise ValueError("expected a positive integer draw count")
    exact = all(isinstance(x, Fraction) for c in cells for x in c)
    if exact:
        # Each contribution x / cell size is an integer in this common unit. Sum those
        # integers during resampling and restore the denominator only after ranking.
        unit = math.lcm(*(len(c) * x.denominator for c in cells for x in c))
        cells = [[x.numerator * (unit // (len(c) * x.denominator)) for x in c] for c in cells]
    combine = sum if exact else fmean
    states = splitmix64(state)
    means = []
    for cell in cells:
        rows = _index_rows(len(cell), next(states), draws)
        means.append([combine(map(cell.__getitem__, row)) for row in rows])
    estimate = combine(map(combine, cells))
    samples = sorted(map(combine, zip(*means)))
    limits = estimate, *nominal_95(samples), nearest_rank(samples, 0.95)
    if exact:
        return PairedMean(*(Fraction(x, unit * len(cells)) for x in limits))
    return PairedMean(*limits)


def wilson(k, n):
    """The 95 % Wilson score interval of k in n (n > 0): sweep::wilson (statistics.hpp)."""
    z = 1.959964  # the standard normal's two-sided 95 % point
    p = k / n
    centre = (p + z * z / (2 * n)) / (1 + z * z / n)
    half = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / (1 + z * z / n)
    return max(0.0, centre - half), min(1.0, centre + half)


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


def shift_range(ends):
    """The values A - B can take given both arms' F points as ranges: an open crossing bounds its
    arm on one side only (above the grid [top, +inf), below it (-inf, bottom]), so the shift lies
    in [A low - B high, A high - B low], infinite where a side is open."""
    return ends[0][0] - ends[1][1], ends[0][1] - ends[1][0]


def interval_95(ranges):
    """Two-sided bounds of draws that are ranges: rank 250 of their minima, rank 9750 of their
    maxima. A finite limit an open draw still has is kept; an open side is infinite, never an
    invented edge."""
    return (nominal_95(sorted(low for low, _ in ranges))[0],
            nominal_95(sorted(high for _, high in ranges))[1])


def open_ends(ends):
    return any(low != high for low, high in ends)


class Curve:
    """One curve's two arms: the whole sample and every draw."""

    def __init__(self, seeds, outcomes, snrs, fer, state=SPLITMIX_STATE):
        per_seed, patterns = curve_patterns(seeds, outcomes, snrs)
        n = len(seeds)
        self.ends = arm_ends(collections.Counter(per_seed), patterns, snrs, fer, n)
        self.draws = [arm_ends(collections.Counter(map(per_seed.__getitem__, row)), patterns, snrs,
                               fer, n) for row in resample_indices(n, state)]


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


def _interval_checks():
    lower, upper = clopper_pearson_lower, clopper_pearson_upper
    tango = tango_paired_upper
    cells = [[0, 1, 2, 4], [0, -1, -2, -4]]
    paired = stratified_paired_interval(cells, 1, 100)
    return [
        (math.isclose(upper(0, 30000), 0.00009985275683344), "no events in 30000"),
        (lower(59, 60) >= 0.90 and round(lower(58, 60), 4) == 0.8988, "59 of 60 needed"),
        (lower(92, 100) >= 0.85 > lower(91, 100), "92 of 100 needed"),
        (math.isclose(upper(0, 320), 0.00931797940888407), "no losses in 320"),
        # A direct sum starting at zero successes underflows near the centre of a large sample.
        (math.isclose(upper(15000, 30000), 0.50476480227813), "large central binomial tail"),
        (lower(0, 1) == 0 and upper(1, 1) == 1, "exact endpoints"),
        # Tango, Statistics in Medicine 17 (1998), 891–908, section 6.2. The published two-sided
        # 95 % limits for 32 pairs with 9 and 3 discordant use the same 20 concordant pairs.
        (round(-tango(0, 3, 9, 20, 0.975), 3) == -0.027
         and round(tango(0, 9, 3, 20, 0.975), 3) == 0.390, "Tango, reversing for the lower end"),
        (0 < tango(800, 0, 0, 200) < 0.02, "agreement leaves uncertainty"),
        (tango(0, 72, 72, 856) < 0.02 < tango(0, 73, 73, 854), "unrounded paired limits"),
        (tango(0, 0, 10, 0) < 0 and tango(0, 10, 0, 0) == 1, "complete disagreement"),
        # Identical index streams in these opposite cells would cancel on every draw.
        (paired.estimate == 0 and paired.low_025 == -0.75 and paired.high_975 == 0.875
         and paired.upper_95 == 0.75
         and paired == stratified_paired_interval(cells, 1, 100), "independent cell streams"),
        (stratified_paired_interval([[3] * 4, [3]], 0, 50) == (3,) * 4, "constant differences"),
        (stratified_paired_interval([[1] * 100, [-1] * 20], 0, 50) == (0,) * 4, "equal weights"),
    ]


def checks():
    """(ok, what) a check, on constructed values: the resampler, the ranks, the adverse end, the
    crossing's cases and the one-sided bound's convention (Codex on 5e1aca5b)."""
    first = splitmix64(0)
    pinned = splitmix64(SPLITMIX_STATE)
    row = resample_indices(500)[0]
    stream = splitmix64(SPLITMIX_STATE)
    other = splitmix64(75101)
    finite = [0.001 * i for i in range(9600)]
    return _interval_checks() + [
        # SplitMix64's published outputs from state 0, then the pinned stream's first three.
        ([next(first) for _ in range(3)] == [0xE220A8397B1DCDAF, 0x6E789E6AA1B965F4,
                                             0x06C45D188009454F], "SplitMix64 from 0"),
        ([next(pinned) for _ in range(3)] == [5821371728995702397, 8582440617484137552,
                                              5464644026540396892], "SplitMix64 from 68801"),
        (len(resample_indices(500)) == RESAMPLES and len(row) == 500
         and list(row[:3]) == [next(stream) % 500 for _ in range(3)], "a draw's indices"),
        # Another start reads its own stream: the R2 campaign's state, 75101.
        (list(resample_indices(500, 75101)[0][:3]) == [next(other) % 500 for _ in range(3)]
         and resample_indices(500, 75101)[0] != row, "another state's draws"),
        (nominal_95(list(range(10000))) == (249, 9749), "ranks 250 and 9750"),
        (state_of("75101") == 75101 and state_of(str(MASK_64)) == MASK_64
         and all(state_of(t) is None for t in ("-1", "1.5", "x", "", str(MASK_64 + 1))),
         "a state's spelling"),
        # A draw's shift as the range its open crossings allow: B never down to F against A at 10
        # is (-inf, -2], A above its highest (12) against B at 8 is [4, +inf).
        (shift_range([(10.0, 10.0), (12.0, math.inf)]) == (-math.inf, -2.0)
         and shift_range([(12.0, math.inf), (8.0, 8.0)]) == (4.0, math.inf), "a draw's range"),
        # Open draws on each side: 200 with A below 6 against B at 8, (-inf, -2]; 300 with A above
        # 12 against B at 14, [-2, +inf); 9500 at A 10, B 8, exactly 2. Rank 250 of the minima is
        # -2 (the 200 -inf under it), rank 9750 of the maxima +inf (300 past 9700); the old rule,
        # each draw at its end least favourable to B, read 2 for the upper bound.
        (interval_95([shift_range([(-math.inf, 6.0), (8.0, 8.0)])] * 200
                     + [shift_range([(12.0, math.inf), (14.0, 14.0)])] * 300
                     + [shift_range([(10.0, 10.0), (8.0, 8.0)])] * 9500) == (-2.0, math.inf),
         "open draws on each side"),
        (all(case_holds(*case) for case in read_cases()), "crossing_cases.csv"),
        # 9600 finite draws within 0.1 dB and 400 open above: the bound is finite and within.
        (nearest_rank(sorted([x * 0.1 / 9.6 for x in finite] + [math.inf] * 400), 0.95) <= 0.1,
         "400 of 10000 open: finite and within"),
        (math.isinf(nearest_rank(sorted(finite[:9400] + [math.inf] * 600), 0.95)),
         "600 of 10000 open: unbounded"),
        (nearest_rank(sorted([0.2] * 9500 + [1.0] * 500), 0.95) == 0.2, "the 95 % point's index"),
    ]
