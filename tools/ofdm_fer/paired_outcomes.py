#!/usr/bin/env python3
"""Two arms of ofdm_fer --outcomes, paired frame by frame.

Usage: paired_outcomes.py --arms A B [--by noise|tx] [--shift] [--max-penalty L] FILE [FILE...]
       paired_outcomes.py --self-test

The arms are two values of one column: the noise (the default) or the TX (ofdm_fer --tx-clip's
plain and clipC). A frame is its setting (rung, geometry, channel, IF filter, dial, pilot spacing,
the window's advance and lock error, prior, the other of noise and TX, SNR) and its seed: arms read
at another advance or lock error are other frames, never paired. For each setting: the frames, and
how many both arms decode, A alone, B alone, neither.
For each pool (geometry, channel, IF filter, dial, advance, lock error, prior, the other of noise
and TX: its rungs, spacings and SNRs together):
the difference in decode rate, A - B, with two 95 % intervals:
- independent pairs, as if every frame were its own draw;
- seed blocks: ofdm_fer runs every point of a run on the same seeds, so a seed's frames share
  their bits, channel and noise across SNRs and rungs. Whole seeds are resampled together across
  the pool's settings (10000 resamples, a fixed generator), the ratio of the sums each time.
--shift: for each curve (a setting without its SNR), each arm's 50 % point and B - A, the SNR B
needs beyond A, with a 95 % interval from resampling whole seeds (the same draw for both arms).
The 50 % point: the first crossing from the low-SNR side, interpolated in logit(FER) between the
two grid points that straddle it (FER held within half a frame of 0 and 1). A curve already at or
under 50 % at its lowest SNR crosses at or below it, one never down to 50 % above its highest:
the point is then a range ([-inf, lowest], [highest, +inf]), and B - A the range [B low - A high,
B high - A low] (Codex on b47adbbc: a point past the grid bounds the shift on one side only).
The interval's lower bound is the 2.5 % point of the draws' lower ends, its upper the 97.5 % of
their upper ends; the draws past the grid are counted, never dropped. A curve of one seed has no
shift ("one seed: none").
The one-sided 95 % upper bound on B - A (Codex on 5e1aca5b): the smallest draw's upper end that
at least 95 % of the draws' upper ends lie at or below (index ceil(0.95 R) - 1 of the R sorted),
+inf when more than 5 % of the draws are open above. It is what tx.md's clip rule reads, with A the
best clip and B a gentler one: the gentler clip's penalty. --max-penalty L: whether that bound
is within L dB, compared before any rounding ("within L": yes or no).

Refused (exit 1): another header, a line of another width, a frame given twice for one arm, and a
frame one arm has and the other lacks. Exit 2: usage.
"""

import collections
import csv
import math
import random
import sys

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,tx,snr_db,seed,decoded,residual_read").split(",")
ARM_COLUMNS = ("noise", "tx")


def setting_of(by):
    """The columns that make a frame's setting when the arms are values of `by`."""
    other = [c for c in ARM_COLUMNS if c != by]
    return ["rung", "geometry", "channel", "if_filter", "dial_hz", "pilot_spacing", "advance",
            "lock_error", "prior"] + other + ["snr_db"]


def pool_of(by):
    """The columns that make a pool when the arms are values of `by`."""
    return ["geometry", "channel", "if_filter", "dial_hz", "advance", "lock_error", "prior"] + \
        [c for c in ARM_COLUMNS if c != by]
RESAMPLES = 10000


def fail(message):
    print(f"paired_outcomes: {message}", file=sys.stderr)
    sys.exit(1)


def number_of(text):
    """`text` as a number's one spelling (repr, '.0' dropped, -0 as 0); None unless finite."""
    try:
        value = float(text) + 0.0
    except ValueError:
        return None
    if not math.isfinite(value):
        return None
    spelled = repr(value)
    return spelled[:-2] if spelled.endswith(".0") else spelled


def geometry_key(text):
    """Restore omitted historical CPs in geometry[/cells][/cpN][/ppmP]."""
    fields = text.split("/")
    if fields[0] not in ("wide", "narrow"):
        return text
    at = 2 if len(fields) > 1 and fields[1].isdecimal() else 1
    if at == len(fields) or fields[at].startswith("ppm"):
        fields.insert(at, "cp96" if fields[0] == "wide" else "cp192")
    return "/".join(fields)


def read(paths, arms, by, columns):
    frames = {arm: {} for arm in arms}
    for path in paths:
        with open(path, newline="") as file:
            rows = csv.reader(file)
            if next(rows, None) != HEADER:
                fail(f"{path}: not ofdm_fer's outcomes header")
            for number, row in enumerate(rows, start=2):
                if len(row) != len(HEADER):
                    fail(f"{path}:{number}: {len(row)} fields, expected {len(HEADER)}")
                line = dict(zip(HEADER, row))
                for field in ("decoded", "residual_read"):
                    if line[field] not in ("0", "1"):
                        fail(f"{path}:{number}: {field} '{line[field]}', expected 0 or 1")
                if line[by] not in frames:
                    continue
                # One spelling per SNR (Codex on b47adbbc: 0 and -0, 10 and 10.0 are one point).
                snr = number_of(line["snr_db"])
                if snr is None:
                    fail(f"{path}:{number}: snr_db '{line['snr_db']}' is not a finite number")
                line = dict(line, snr_db=snr, geometry=geometry_key(line["geometry"]))
                key = tuple(line[c] for c in columns) + (line["seed"],)
                if key in frames[line[by]]:
                    fail(f"{path}:{number}: frame {key} given twice for {line[by]}")
                frames[line[by]][key] = line["decoded"] == "1"
    a, b = (frames[arm] for arm in arms)
    for one, other, name in ((a, b, arms[1]), (b, a, arms[0])):
        missing = [key for key in one if key not in other]
        if missing:
            fail(f"{len(missing)} frames have no {name} outcome, the first {missing[0]}")
    return a, b


def interval(only_a, only_b, n):
    se = math.sqrt(max(0.0, only_a + only_b - (only_a - only_b) ** 2 / n)) / n
    diff = (only_a - only_b) / n
    return diff - 1.96 * se, diff + 1.96 * se


def seed_blocks(blocks):
    seeds = sorted(blocks)
    generator = random.Random(20261213)
    diffs = []
    for _ in range(RESAMPLES):
        d = n = 0
        for _ in seeds:
            bd, bn = blocks[generator.choice(seeds)]
            d += bd
            n += bn
        diffs.append(d / n)
    diffs.sort()
    return diffs[int(0.025 * RESAMPLES)], diffs[int(0.975 * RESAMPLES) - 1]


def fifty(points, frames):
    """The 50 % point of [(snr, fer)] in ascending SNR, as a range (low, high): one point where it
    crosses on the grid, else [-inf, lowest SNR] or [highest SNR, +inf]."""
    def logit(fer):
        held = min(max(fer, 0.5 / frames), 1.0 - 0.5 / frames)
        return math.log(held / (1.0 - held))
    if points[0][1] <= 0.5:
        return -math.inf, points[0][0]
    for (x0, f0), (x1, f1) in zip(points, points[1:]):
        if f0 > 0.5 >= f1:
            l0, l1 = logit(f0), logit(f1)
            x = x0 if l0 == l1 else x0 + (x1 - x0) * (0.0 - l0) / (l1 - l0)
            return x, x
    return points[-1][0], math.inf


def curve_shift(seeds, outcomes, snrs):
    """B's 50 % point minus A's over `seeds` (a draw, repeats allowed): the range (low, high) it
    lies in, and each arm's range."""
    ends = []
    for arm in (0, 1):
        points = []
        for snr in snrs:
            lost = sum(1 for seed in seeds if not outcomes[snr][seed][arm])
            points.append((snr, lost / len(seeds)))
        ends.append(fifty(points, len(seeds)))
    (a_low, a_high), (b_low, b_high) = ends
    return (b_low - a_high, b_high - a_low), ends


def upper_95(highs):
    """The one-sided 95 % upper bound of sorted draws' upper ends: the smallest value at least 95 %
    of them lie at or below."""
    return highs[math.ceil(0.95 * len(highs)) - 1]


def within(upper, max_penalty):
    """Whether a one-sided bound is within the allowance, compared unrounded (+inf never is)."""
    return upper <= max_penalty


def self_test():
    """The one-sided bound's convention on constructed draws (Codex on 5e1aca5b)."""
    finite = [0.001 * i for i in range(9600)]
    checks = [
        # 9600 finite draws within 0.1 dB and 400 open above: the bound is finite and within.
        (upper_95(sorted([x * 0.1 / 9.6 for x in finite] + [math.inf] * 400)) <= 0.1,
         "400 of 10000 open: finite and within"),
        # 600 of 10000 open above: more than 5 %, the bound is open.
        (math.isinf(upper_95(sorted(finite[:9400] + [math.inf] * 600))),
         "600 of 10000 open: unbounded"),
        # A bound of 0.104 dB prints +0.10 but is not within 0.10; an open bound never is.
        (not within(upper_95(sorted([0.104] * 10000)), 0.10) and db(0.104) == "+0.10",
         "0.104 is over 0.10 before rounding"),
        (not within(math.inf, 1e9) and within(0.1, 0.1), "within's edges"),
        # Exactly 95 % at or below 0.2, the rest at 1: the bound is 0.2.
        (upper_95(sorted([0.2] * 9500 + [1.0] * 500)) == 0.2, "the 95 % point's index"),
    ]
    failed = [what for ok, what in checks if not ok]
    for what in failed:
        print(f"self-test failed: {what}", file=sys.stderr)
    print("self-test passed" if not failed else "self-test FAILED")
    return 1 if failed else 0


def shift_bounds(seeds, outcomes, snrs):
    generator = random.Random(20261213)
    low, high = [], []
    censored = 0
    for _ in range(RESAMPLES):
        draw = [generator.choice(seeds) for _ in seeds]
        (d_low, d_high), _ = curve_shift(draw, outcomes, snrs)
        low.append(d_low)
        high.append(d_high)
        censored += d_low != d_high
    low.sort()
    high.sort()
    return low[int(0.025 * RESAMPLES)], high[int(0.975 * RESAMPLES) - 1], upper_95(high), censored


def db(value):
    """A shift, a point or a bound in dB: -inf or +inf where the grid leaves it open."""
    if math.isinf(value):
        return "+inf" if value > 0 else "-inf"
    return f"{value:+.2f}"


def span(low, high, signed=True):
    """A range as printed: one number when it is one, else 'below X', 'above X' or 'any'."""
    show = db if signed else (lambda v: db(v).removeprefix("+"))
    if low == high:
        return show(low)
    if math.isinf(low) and math.isinf(high):
        return "any"
    return f"below {show(high)}" if math.isinf(low) else f"above {show(low)}"


def print_shifts(a, b, columns, arms, max_penalty=None):
    curves = collections.defaultdict(lambda: collections.defaultdict(dict))
    for key, decoded_a in a.items():
        curves[key[:-2]][float(key[-2])][key[-1]] = (decoded_a, b[key])
    print()
    print(f"| {' | '.join(columns[:-1])} | {arms[0]} 50 % dB | {arms[1]} 50 % dB | "
          f"{arms[1]} - {arms[0]} dB | seed blocks 95 % | one-sided 95 % upper |"
          + ("" if max_penalty is None else f" within {max_penalty:g} |")
          + " resamples past the grid |")
    print("|" + " --- |" * (len(columns) + 5 + (max_penalty is not None)))
    for curve in sorted(curves):
        outcomes = curves[curve]
        snrs = sorted(outcomes)
        seeds = sorted(set.intersection(*(set(outcomes[x]) for x in snrs)))
        if len(seeds) != len(outcomes[snrs[0]]) or any(len(outcomes[x]) != len(seeds) for x in snrs):
            fail(f"curve {curve}: its SNRs do not hold the same seeds")
        if len(seeds) < 2:
            # Codex on ede2b494: one seed clamps both ends' FER to 0.5 and has no spread to resample.
            print(f"| {' | '.join(curve)} | one seed: none | - | - | - | - |"
                  + ("" if max_penalty is None else " - |") + " 0 |")
            continue
        (d_low, d_high), ends = curve_shift(seeds, outcomes, snrs)
        low, high, upper, censored = shift_bounds(seeds, outcomes, snrs)
        verdict = "" if max_penalty is None else f" {'yes' if within(upper, max_penalty) else 'no'} |"
        print(f"| {' | '.join(curve)} | {span(*ends[0], signed=False)} | "
              f"{span(*ends[1], signed=False)} | {span(d_low, d_high)} | {db(low)} to {db(high)} | "
              f"{db(upper)} |{verdict} {censored} |")


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if len(argv) < 5 or argv[1] != "--arms" or argv[2] == argv[3]:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    arms = (argv[2], argv[3])
    paths = argv[4:]
    by = "noise"
    shift = False
    max_penalty = None
    while paths and paths[0] in ("--by", "--shift", "--max-penalty"):
        if paths[0] == "--shift":
            shift, paths = True, paths[1:]
            continue
        if paths[0] == "--max-penalty":
            value = number_of(paths[1]) if len(paths) >= 3 else None
            if value is None:
                print(__doc__.split("\n\n")[1], file=sys.stderr)
                return 2
            max_penalty, paths = float(value), paths[2:]
            continue
        if len(paths) < 3 or paths[1] not in ARM_COLUMNS:
            print(__doc__.split("\n\n")[1], file=sys.stderr)
            return 2
        by, paths = paths[1], paths[2:]
    if not paths or (max_penalty is not None and not shift):
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    if by == "tx" and "phy" in arms:
        # Codex on 2601e25b: phy's SNR is per-carrier Es/N0, a rendered TX's is PEP over the noise
        # in 3 kHz; equal numbers are different powers, and the TX filter shifts the frame.
        print("phy and a rendered TX (plain, clipC) run on different SNR scales: never paired",
              file=sys.stderr)
        return 2
    columns = setting_of(by)
    pool_columns = pool_of(by)
    a, b = read(paths, arms, by, columns)
    if not a:
        fail(f"no frame of {arms[0]} or {arms[1]}")
    settings = collections.defaultdict(lambda: [0, 0, 0, 0])  # both, A only, B only, neither
    pools = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0]))
    for key, decoded_a in a.items():
        decoded_b = b[key]
        cell = 0 if decoded_a and decoded_b else 1 if decoded_a else 2 if decoded_b else 3
        settings[key[:-1]][cell] += 1
        line = dict(zip(columns, key[:-1]))
        block = pools[tuple(line[c] for c in pool_columns)][key[-1]]
        block[0] += (1 if cell == 1 else -1 if cell == 2 else 0)
        block[1] += 1
    print(f"| {' | '.join(columns)} | frames | both | {arms[0]} only | {arms[1]} only | neither |")
    print("|" + " --- |" * (len(columns) + 5))
    for setting in sorted(settings):
        both, only_a, only_b, neither = settings[setting]
        print(f"| {' | '.join(setting)} | {both + only_a + only_b + neither} | {both} | {only_a} "
              f"| {only_b} | {neither} |")
    print()
    print(f"| {' | '.join(pool_columns)} | frames | seeds | {arms[0]} only | {arms[1]} only | "
          f"{arms[0]} - {arms[1]} | independent pairs 95 % | seed blocks 95 % |")
    print("|" + " --- |" * (len(pool_columns) + 7))
    for pool in sorted(pools):
        blocks = pools[pool]
        n = sum(bn for _, bn in blocks.values())
        cells = [0, 0]
        for key, decoded_a in a.items():
            line = dict(zip(columns, key[:-1]))
            if tuple(line[c] for c in pool_columns) == pool and decoded_a != b[key]:
                cells[0 if decoded_a else 1] += 1
        low, high = interval(cells[0], cells[1], n)
        # Codex on 79a7413d: one seed resamples itself; there is no spread between seeds to show.
        blocked = "one seed: none"
        if len(blocks) >= 2:
            block_low, block_high = seed_blocks({s: tuple(v) for s, v in blocks.items()})
            blocked = f"{100 * block_low:+.2f} to {100 * block_high:+.2f}"
        print(f"| {' | '.join(pool)} | {n} | {len(blocks)} | {cells[0]} | {cells[1]} | "
              f"{100 * (cells[0] - cells[1]) / n:+.2f} pp | {100 * low:+.2f} to {100 * high:+.2f} | "
              f"{blocked} |")
    if shift:
        print_shifts(a, b, columns, arms, max_penalty)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
