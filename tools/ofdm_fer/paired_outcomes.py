#!/usr/bin/env python3
"""Two arms of ofdm_fer --outcomes, paired frame by frame.

Usage: paired_outcomes.py --arms A B [--by noise|tx] [--state S] [--shift [--fer F]
                          [--max-penalty L] [--exact]] FILE...
       paired_outcomes.py --arms A B [--by noise|tx] [--state S] [--fer F] [--exact]
                          --joint FILE,FILE[,FILE...]
       paired_outcomes.py --self-test

The arms are two values of one column: the noise (the default) or the TX (ofdm_fer --tx-clip's
plain and clipC, robust_fer's --tx-label). A frame is its setting (rung, geometry, channel, IF
filter, dial, pilot spacing, the window's advance and lock error, prior, the other of noise and TX,
SNR) and its seed: arms read at another advance or lock error are other frames, never paired. For
each setting: the frames, and how many both arms decode, A alone, B alone, neither.
For each pool (geometry, channel, IF filter, dial, advance, lock error, prior, the other of noise
and TX: its rungs, spacings and SNRs together): the decode-rate difference A - B, 95 % intervals:
- independent pairs, as if every frame were its own draw;
- seed blocks: a run's frames of one seed share bits, channel and noise across SNRs and rungs, so
  whole seeds are resampled together across the pool's settings, the ratio of the sums each time.
Resampling: RESAMPLES (10000) draws of n seeds with replacement, n the seeds of the pool or curve,
each index a SplitMix64 output mod n, the generator started at --state S (default 68801, R1's;
the output names it) and read draw by draw: one index matrix for every pool, curve and file of n
seeds. Two-sided bounds are the nearest ranks 250 and 9750 of the sorted draws.
--shift: for each curve (a setting without its SNR), each arm's F point (--fer F, 0 < F < 1,
default 0.5) over every SNR the files hold for it, and the shift: B - A, the SNR B needs beyond A,
and A - B, positive when B needs less. The F point is sweep::crossingDb's (statistics.hpp): the
first point at or under F from the low-SNR side, that point when its FER is F exactly, else
logit(FER) interpolated between it and the point before (FER held half a frame inside 0 and 1);
tools/sweep_common/crossing_cases.csv pins both on the same curves. A curve already under F at its
lowest SNR crosses below it, one never down to F above its highest: the point is then a range
([-inf, lowest], [highest, +inf]), and a point estimate open in the whole sample prints
"unresolved (setup limit)", never a number. Each draw recomputes both arms; its shift is the range
its open crossings allow, [A low - B high, A high - B low], infinite where a side is open: A - B's
nominal 95 % is rank 250 of the draws' minima and rank 9750 of their maxima. The one-sided 95 %
upper bound on B - A is rank 9500 of B - A's maxima (+inf when more than 5 % are open above): what
tx.md's clip rule reads, with A the best clip and B a gentler one. --max-penalty L: whether that
bound is within L dB, compared before any rounding ("within L": yes or no). --exact prints every
point and bound unrounded (number_of's spelling): -0.499 is not -0.50. A curve of one seed has no
shift.
--joint: one curve a file (Good, Moderate and Poor, say), the same seeds in each: each file's A - B
and the mean over the files, every draw the same resample of the seeds in all of them, the mean's
range in a draw the files' minima summed and their maxima summed, over the files.
Every interval is nominal 95 %, selection-dependent and not simultaneous; the output says so.

Refused (exit 1): another header, a line of another width, a frame given twice for one arm, and a
frame one arm has and the other lacks. Exit 2: usage.
"""

import collections
import csv
import math
import os
import sys

# The tools' statistics in Python beside their C++ (sweep_common/statistics.hpp), imported from the
# source tree without leaving a cache there.
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                                "sweep_common"))
import sweep_statistics  # noqa: E402
from sweep_statistics import (RESAMPLES, Curve, interval_95, nearest_rank,  # noqa: E402
                              open_ends, paired_interval, seed_blocks, shift_range, state_of)

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,tx,snr_db,seed,decoded,residual_read").split(",")
# The frame's readings through rx, appended after the outcome in the order they were added. A file
# of an earlier header (without them, or without the later ones) pairs alike: the columns above are
# all a pairing reads.
READING = ["bit_information", "carrier_snr_db", "chirp_snr_db"]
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
            header = next(rows, None)
            if header is None or header[:len(HEADER)] != HEADER or header[len(HEADER):] != READING[
                    :len(header) - len(HEADER)]:
                fail(f"{path}: not ofdm_fer's outcomes header")
            for number, row in enumerate(rows, start=2):
                if len(row) != len(header):
                    fail(f"{path}:{number}: {len(row)} fields, expected {len(header)}")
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


def db(value, exact=False):
    """A shift, a point or a bound in dB: -inf or +inf where open; with --exact its unrounded
    spelling (number_of's), else two decimals."""
    if math.isinf(value):
        return "+inf" if value > 0 else "-inf"
    return number_of(repr(value)) if exact else f"{value:+.2f}"


UNRESOLVED = "unresolved (setup limit)"


def point(low, high, exact=False, signed=True):
    """A point estimate from the whole sample: its value, or UNRESOLVED when the grid leaves it a
    range, never a number."""
    if low != high:
        return UNRESOLVED
    return db(low, exact) if signed or exact else db(low).removeprefix("+")


def within(upper, max_penalty):
    """Whether a one-sided bound is within the allowance, compared unrounded (+inf never is)."""
    return upper <= max_penalty


NOMINAL = ("Intervals: nominal 95 %, selection-dependent; not simultaneous. A draw's shift is the "
           "range its open crossings allow: the lower bound ranks the draws' minima, the upper their "
           "maxima. Whole seeds resampled from SplitMix64 state {state}.")


def level(fer):
    return f"{100 * fer:g} %"


def curves_of(a, b):
    """{curve: {snr: {seed: (A decoded, B decoded)}}}, a curve a setting without its SNR."""
    curves = collections.defaultdict(lambda: collections.defaultdict(dict))
    for key, decoded_a in a.items():
        curves[key[:-2]][float(key[-2])][key[-1]] = (decoded_a, b[key])
    return curves


def seeds_of(curve, outcomes):
    """The curve's seeds, the same at every SNR."""
    snrs = sorted(outcomes)
    seeds = sorted(set.intersection(*(set(outcomes[x]) for x in snrs)))
    if any(len(outcomes[x]) != len(seeds) for x in snrs):
        fail(f"curve {curve}: its SNRs do not hold the same seeds")
    return seeds, snrs


def print_shifts(a, b, columns, arms, fer, state, max_penalty=None, exact=False):
    print()
    print(f"| {' | '.join(columns[:-1])} | {arms[0]} {level(fer)} dB | {arms[1]} {level(fer)} dB | "
          f"{arms[1]} - {arms[0]} dB | {arms[0]} - {arms[1]} dB (+: {arms[1]} better) | "
          f"{arms[0]} - {arms[1]} nominal 95 % | {arms[1]} - {arms[0]} one-sided 95 % upper |"
          + ("" if max_penalty is None else f" within {max_penalty:g} |") + " draws not bracketed |")
    print("|" + " --- |" * (len(columns) + 6 + (max_penalty is not None)))
    curves = curves_of(a, b)
    for name in sorted(curves):
        seeds, snrs = seeds_of(name, curves[name])
        if len(seeds) < 2:
            # Codex on ede2b494: one seed clamps both ends' FER to 0.5 and has no spread to resample.
            print(f"| {' | '.join(name)} | one seed: none | - | - | - | - | - |"
                  + ("" if max_penalty is None else " - |") + " 0 |")
            continue
        curve = Curve(seeds, curves[name], snrs, fer, state)
        ends = curve.ends
        ranges = [shift_range(draw) for draw in curve.draws]
        # The one-sided bound on B - A by the same rule on its side: rank 9500 of B - A's maxima.
        upper = nearest_rank(sorted(draw[1][1] - draw[0][0] for draw in curve.draws), 0.95)
        verdict = "" if max_penalty is None else f" {'yes' if within(upper, max_penalty) else 'no'} |"
        low, high = interval_95(ranges)
        shift = shift_range(ends)
        print(f"| {' | '.join(name)} | {point(*ends[0], exact, False)} | "
              f"{point(*ends[1], exact, False)} | {point(ends[1][0] - ends[0][1], ends[1][1] - ends[0][0], exact)} | "
              f"{point(*shift, exact)} | {db(low, exact)} to {db(high, exact)} | {db(upper, exact)} |"
              f"{verdict} {sum(open_ends(draw) for draw in curve.draws)} |")
    print()
    print(NOMINAL.format(state=state))


def joint_curve(path, arms, by):
    """A --joint file's one curve: its name, seeds and Curve inputs."""
    a, b = read([path], arms, by, setting_of(by))
    curves = curves_of(a, b)
    if len(curves) != 1:
        fail(f"{path}: {len(curves)} curves, --joint takes one a file")
    (name, outcomes), = curves.items()
    seeds, snrs = seeds_of(name, outcomes)
    return name, seeds, outcomes, snrs


def print_joint(paths, arms, by, fer, state, exact=False):
    parts = [joint_curve(path, arms, by) for path in paths]
    if any(seeds != parts[0][1] for _, seeds, _, _ in parts) or len(parts[0][1]) < 2:
        fail("--joint: the files must hold the same seeds, two or more")
    curves = [Curve(seeds, outcomes, snrs, fer, state) for _, seeds, outcomes, snrs in parts]
    print(f"| file | curve | {arms[0]} {level(fer)} dB | {arms[1]} {level(fer)} dB | "
          f"{arms[0]} - {arms[1]} dB (+: {arms[1]} better) | nominal 95 % | draws not bracketed |")
    print("|" + " --- |" * 7)
    for path, (name, _, _, _), curve in zip(paths, parts, curves):
        low, high = interval_95([shift_range(draw) for draw in curve.draws])
        print(f"| {path} | {' / '.join(name)} | {point(*curve.ends[0], exact, False)} | "
              f"{point(*curve.ends[1], exact, False)} | {point(*shift_range(curve.ends), exact)} | "
              f"{db(low, exact)} to {db(high, exact)} | "
              f"{sum(open_ends(draw) for draw in curve.draws)} |")
    k = len(curves)
    # The mean's range in a draw: the sum of the files' minima, and of their maxima, over k.
    means = [tuple(sum(shift_range(c.draws[r])[side] for c in curves) / k for side in (0, 1))
             for r in range(RESAMPLES)]
    whole = tuple(sum(shift_range(c.ends)[side] for c in curves) / k for side in (0, 1))
    low, high = interval_95(means)
    unbracketed = sum(any(open_ends(c.draws[r]) for c in curves) for r in range(RESAMPLES))
    print(f"| mean of {k} | - | - | - | {point(*whole, exact)} | {db(low, exact)} to "
          f"{db(high, exact)} | {unbracketed} |")
    print()
    print(NOMINAL.format(state=state))


def print_tables(a, b, columns, pool_columns, arms, state):
    """Per setting: both, A only, B only, neither; per pool, the decode-rate difference."""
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
        low, high = paired_interval(cells[0], cells[1], n)
        # Codex on 79a7413d: one seed resamples itself; there is no spread between seeds to show.
        blocked = "one seed: none"
        if len(blocks) >= 2:
            block_low, block_high = seed_blocks({s: tuple(v) for s, v in blocks.items()}, state)
            blocked = f"{100 * block_low:+.2f} to {100 * block_high:+.2f}"
        print(f"| {' | '.join(pool)} | {n} | {len(blocks)} | {cells[0]} | {cells[1]} | "
              f"{100 * (cells[0] - cells[1]) / n:+.2f} pp | {100 * low:+.2f} to {100 * high:+.2f} | "
              f"{blocked} |")


def self_test():
    """The statistics' checks (sweep_statistics.checks), then the clip rule's verdict."""
    checks = sweep_statistics.checks() + [
        # A bound of 0.104 dB prints +0.10 but is not within 0.10; an open bound never is.
        (not within(0.104, 0.10) and db(0.104) == "+0.10", "0.104 is over 0.10 before rounding"),
        (not within(math.inf, 1e9) and within(0.1, 0.1), "within's edges"),
        # --exact spells what two decimals round away: -0.499 is not -0.50, 0.004 not +0.00.
        (db(-0.499, True) == "-0.499" and db(0.004, True) == "0.004" and db(2.0, True) == "2"
         and db(-math.inf, True) == "-inf", "--exact's spelling"),
        (point(10.0, math.inf) == UNRESOLVED and point(-2.0, -2.0) == "-2.00"
         and point(9.0, 9.0, False, False) == "9.00", "an open point is no number"),
    ]
    failed = [what for ok, what in checks if not ok]
    for what in failed:
        print(f"self-test failed: {what}", file=sys.stderr)
    print("self-test passed" if not failed else "self-test FAILED")
    return 1 if failed else 0


def usage():
    print(__doc__.split("\n\n")[1], file=sys.stderr)
    return 2


def parse(args):
    """The options and the files, or None for a usage error."""
    options = {"by": "noise", "shift": False, "exact": False, "max_penalty": None, "fer": None,
               "joint": None, "state": sweep_statistics.SPLITMIX_STATE}
    while args and args[0] in ("--by", "--shift", "--exact", "--max-penalty", "--fer", "--joint",
                               "--state"):
        if args[0] in ("--shift", "--exact"):
            options[args[0][2:]], args = True, args[1:]
            continue
        if len(args) < 2:
            return None
        key, value, args = args[0], args[1], args[2:]
        if key == "--by":
            if value not in ARM_COLUMNS:
                return None
            options["by"] = value
        elif key == "--state":
            options["state"] = state_of(value)
        elif key == "--joint":
            options["joint"] = value.split(",")
            if len(options["joint"]) < 2 or "" in options["joint"]:
                return None
        else:
            number = number_of(value)
            if number is None:
                return None
            options["fer" if key == "--fer" else "max_penalty"] = float(number)
    fer, joint = options["fer"], options["joint"]
    if (fer is not None and not 0.0 < fer < 1.0) or (fer is not None and not (options["shift"] or joint)):
        return None
    if options["max_penalty"] is not None and not options["shift"]:
        return None
    if options["exact"] and not (options["shift"] or joint):
        return None
    if options["state"] is None or bool(joint) == bool(args) or (joint and options["shift"]):
        return None
    return options, args


def main(argv):
    if argv[1:] == ["--self-test"]:
        return self_test()
    if len(argv) < 5 or argv[1] != "--arms" or argv[2] == argv[3]:
        return usage()
    arms = (argv[2], argv[3])
    parsed = parse(argv[4:])
    if parsed is None:
        return usage()
    options, paths = parsed
    by, state = options["by"], options["state"]
    fer = 0.5 if options["fer"] is None else options["fer"]
    if by == "tx" and "phy" in arms:
        # Codex on 2601e25b: phy's SNR is per-carrier Es/N0, a rendered TX's is PEP over the noise
        # in 3 kHz; equal numbers are different powers, and the TX filter shifts the frame.
        print("phy and a rendered TX (plain, clipC) run on different SNR scales: never paired",
              file=sys.stderr)
        return 2
    if options["joint"]:
        print_joint(options["joint"], arms, by, fer, state, options["exact"])
        return 0
    columns = setting_of(by)
    a, b = read(paths, arms, by, columns)
    if not a:
        fail(f"no frame of {arms[0]} or {arms[1]}")
    print_tables(a, b, columns, pool_of(by), arms, state)
    if options["shift"]:
        print_shifts(a, b, columns, arms, fer, state, options["max_penalty"], options["exact"])
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
