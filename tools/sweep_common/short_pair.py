#!/usr/bin/env python3
"""Question 2. Pick four pilot points, then check all eight paired comparisons."""
import argparse
import csv
import os
import re
import sys
from collections import Counter, namedtuple
from fractions import Fraction

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sweep_statistics as stats  # noqa: E402

HEADER = "run_id,cell,seed,role,channel,snr_db,code,sig_decoded,f3_decoded".split(",")
Block = namedtuple("Block", "role channel db first count")
CHANNELS = ("awgn", "good", "moderate", "poor")
PILOT, PAIRS = 200, 1000
TARGET = 9 * PILOT // 10


def pilot_blocks():
    first = 1_061_000
    for channel in CHANNELS:
        for db in range(-14, 1, 2) if channel == "awgn" else range(-10, 11, 2):
            yield Block("pilot", channel, db, first, PILOT)
            first += PILOT


def paired_blocks(points):
    first = 1_070_000
    for channel in CHANNELS:
        for role in ("call", "answer"):
            yield Block(role, channel, points[channel][0], first, PAIRS)
            first += PAIRS


def choose(counts):
    """Interpolate the upward crossing that holds through the highest pilot point."""
    grid = sorted(counts)
    last = max((i for i, db in enumerate(grid) if counts[db] < TARGET), default=-1)
    if last == -1:
        return grid[0], "at_or_below"
    if last + 1 == len(grid):
        return None, "inconclusive"
    low, high = grid[last:last + 2]
    exact = low + Fraction((TARGET - counts[low]) * (high - low), counts[high] - counts[low])
    steps, rest = divmod(2 * exact, 1)
    return (steps + (rest > Fraction(1, 2))) / 2, "crossing"


def read(paths, blocks):
    """One observation per allocated stream. Do not truncate or promote a later seed."""
    blocks = tuple(blocks)
    pending = {seed: b for b in blocks for seed in range(b.first, b.first + b.count)}
    counts = {b: Counter() for b in blocks}
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.reader(file, strict=True)
            try:
                if next(reader, None) != HEADER:
                    raise ValueError("wrong header")
                for fields in reader:
                    run, cell, seed, role, channel, db, code, sig, third = fields
                    if not run or not re.fullmatch(r"[A-Za-z0-9_-]+", cell):
                        raise ValueError("invalid run or cell")
                    if not seed.isascii() or not seed.isdecimal():
                        raise ValueError("invalid seed")
                    point = pending.pop(int(seed), None)
                    if point is None:
                        raise ValueError(f"duplicate or unplanned seed {seed}")
                    if ((role, channel, code) != (point.role, point.channel, "336")
                            or not re.fullmatch(r"-?[0-9]+(?:\.[0-9]+)?", db)
                            or Fraction(db) != point.db):
                        raise ValueError(f"wrong point or code for seed {seed}")
                    allowed = ("",) if role == "pilot" else ("0", "1")
                    if sig not in allowed or third not in ("0", "1"):
                        raise ValueError("invalid or missing verdict")
                    counts[point][third == "1", sig == "1"] += 1
            except (ValueError, csv.Error) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error
    if pending:
        raise ValueError(f"missing seed {min(pending)} ({len(pending)} absent)")
    return counts


def report(fit, validation):
    pilots = read(fit, pilot_blocks())
    points = {ch: choose({b.db: counts[True, False] for b, counts in pilots.items()
                          if b.channel == ch}) for ch in CHANNELS}
    lines = ["Q2 channel snr_db method call_start answer_start"]
    missing = [ch for ch, (db, _) in points.items() if db is None]
    if missing:
        return [f"Q2 {ch} INCONCLUSIVE" for ch in missing] + ["Q2 INCONCLUSIVE"]
    pairs = list(paired_blocks(points))
    for call, answer in zip(pairs[::2], pairs[1::2]):
        method = points[call.channel][1]
        lines.append(f"Q2 {call.channel} {call.db:g} {method} {call.first} {answer.first}")
    if not validation:
        return lines
    results = read(validation, pairs)
    lines.append("Q2 channel role both only_f3 only_signature neither upper95 result")
    passed = True
    for b, counts in results.items():
        cells = [counts[f3, sig] for f3 in (True, False) for sig in (True, False)]
        upper = stats.tango_paired_upper(*cells)
        ok = upper <= 0.02
        passed &= ok
        verdict = "PASS" if ok else "FAIL"
        lines.append(" ".join(map(str, ("Q2", b.channel, b.role, *cells, upper, verdict))))
    lines.append("Q2 PASS" if passed else "Q2 FAIL")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--pilot", required=True, nargs="+", action="extend")
    parser.add_argument("--paired", nargs="+", action="extend")
    args = parser.parse_args()
    try:
        lines = report(args.pilot, args.paired)
    except (OSError, ValueError) as error:
        print(f"short_pair: {error}", file=sys.stderr)
        return 1
    print(*lines, sep="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
