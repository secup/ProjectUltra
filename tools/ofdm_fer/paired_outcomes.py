#!/usr/bin/env python3
"""Two noise arms of ofdm_fer --outcomes, paired frame by frame.

Usage: paired_outcomes.py --arms A B FILE [FILE...]

A frame is its setting (rung, geometry, channel, IF filter, dial, pilot spacing, the window's
advance and lock error, prior, SNR) and its seed: arms read at another advance or lock error are
other frames, never paired. For each setting: the frames, and how many both arms decode, A alone,
B alone, neither. For each pool (geometry, channel, IF filter, dial, advance, lock error, prior:
its rungs, spacings and SNRs together):
the difference in decode rate, A - B, with two 95 % intervals:
- independent pairs, as if every frame were its own draw;
- seed blocks: ofdm_fer runs every point of a run on the same seeds, so a seed's frames share
  their bits, channel and noise across SNRs and rungs. Whole seeds are resampled together across
  the pool's settings (10000 resamples, a fixed generator), the ratio of the sums each time.

Refused (exit 1): another header, a line of another width, a frame given twice for one arm, and a
frame one arm has and the other lacks. Exit 2: usage.
"""

import collections
import csv
import math
import random
import sys

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,snr_db,seed,decoded,residual_read").split(",")
SETTING = ["rung", "geometry", "channel", "if_filter", "dial_hz", "pilot_spacing", "advance",
           "lock_error", "prior", "snr_db"]
POOL = ["geometry", "channel", "if_filter", "dial_hz", "advance", "lock_error", "prior"]
RESAMPLES = 10000


def fail(message):
    print(f"paired_outcomes: {message}", file=sys.stderr)
    sys.exit(1)


def read(paths, arms):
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
                if line["noise"] not in frames:
                    continue
                key = tuple(line[c] for c in SETTING) + (line["seed"],)
                if key in frames[line["noise"]]:
                    fail(f"{path}:{number}: frame {key} given twice for {line['noise']}")
                frames[line["noise"]][key] = line["decoded"] == "1"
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


def main(argv):
    if len(argv) < 5 or argv[1] != "--arms" or argv[2] == argv[3]:
        print(__doc__.split("\n\n")[1], file=sys.stderr)
        return 2
    arms = (argv[2], argv[3])
    a, b = read(argv[4:], arms)
    if not a:
        fail(f"no frame of {arms[0]} or {arms[1]}")
    settings = collections.defaultdict(lambda: [0, 0, 0, 0])  # both, A only, B only, neither
    pools = collections.defaultdict(lambda: collections.defaultdict(lambda: [0, 0]))
    for key, decoded_a in a.items():
        decoded_b = b[key]
        cell = 0 if decoded_a and decoded_b else 1 if decoded_a else 2 if decoded_b else 3
        settings[key[:-1]][cell] += 1
        line = dict(zip(SETTING, key[:-1]))
        block = pools[tuple(line[c] for c in POOL)][key[-1]]
        block[0] += (1 if cell == 1 else -1 if cell == 2 else 0)
        block[1] += 1
    print(f"| {' | '.join(SETTING)} | frames | both | {arms[0]} only | {arms[1]} only | neither |")
    print("|" + " --- |" * (len(SETTING) + 5))
    for setting in sorted(settings):
        both, only_a, only_b, neither = settings[setting]
        print(f"| {' | '.join(setting)} | {both + only_a + only_b + neither} | {both} | {only_a} "
              f"| {only_b} | {neither} |")
    print()
    print(f"| {' | '.join(POOL)} | frames | seeds | {arms[0]} only | {arms[1]} only | "
          f"{arms[0]} - {arms[1]} | independent pairs 95 % | seed blocks 95 % |")
    print("|" + " --- |" * (len(POOL) + 7))
    for pool in sorted(pools):
        blocks = pools[pool]
        n = sum(bn for _, bn in blocks.values())
        cells = [0, 0]
        for key, decoded_a in a.items():
            line = dict(zip(SETTING, key[:-1]))
            if tuple(line[c] for c in POOL) == pool and decoded_a != b[key]:
                cells[0 if decoded_a else 1] += 1
        low, high = interval(cells[0], cells[1], n)
        block_low, block_high = seed_blocks({s: tuple(v) for s, v in blocks.items()})
        print(f"| {' | '.join(pool)} | {n} | {len(blocks)} | {cells[0]} | {cells[1]} | "
              f"{100 * (cells[0] - cells[1]) / n:+.2f} pp | {100 * low:+.2f} to {100 * high:+.2f} | "
              f"{100 * block_low:+.2f} to {100 * block_high:+.2f} |")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
