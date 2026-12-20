#!/usr/bin/env python3
"""Rate's short-chirp rows for the short call's frames 3 and 4 (docs/design/rate.md, Short
chirps) from transfer_sweep outcomes of three arms over the same calls (docs/design/tools.md):
ff (--frame3-chirp full --frame4-chirp full), ss (both short) and fs (frame 3 full, frame 4 short).

Frame 3 pairs fs with ss: both request frame 4 Short, so frame 3 differs only in its chirp. Frame
4 pairs ff with fs: frame 3 went behind the full chirp in both. A pair counts where both arms sent
the frame at the same code, keyed it on the same sample and named its chirp from the same
signature reading. Every arm holds the same calls at the same radio settings, and each physical
trial (channel, seed, call) once: a seed reused at another SNR or label is refused.

A cell is a frame, sent code, channel and 3 dB bin of the reading the chirp was named from (bin
b holds readings in [b - 1.5, b + 1.5)). Its bound is the exact one-sided 95 % Clopper-Pearson
upper limit on the share of pairs the full chirp decoded and the short one lost, which bounds the
short chirp's extra loss. Within one frame and channel (a series) the loss does not rise with the
reading, so a series' bound at a bin is the lowest of its qualifying cells (MIN_PAIRS pairs) at
or below it; a series whose cells contradict that (a higher bin's exact lower limit above a lower
bin's upper one) certifies nothing. A code's share at a bin is the worst series', counted once
every series of that code has a qualifying cell at or below the bin (a series with none leaves
its code Full). Each share holds from its bin's upper edge; a plateau keeps its right end just
before the next drop, so rate's linear lookup never cuts under it.
Usage: chirp_rows.py --ff FILE [FILE ...] --ss FILE [...] --fs FILE [...] [--retry-s 30]"""
import argparse
import csv
import math
import os
import sys
from collections import Counter, defaultdict

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_call as study  # noqa: E402
import sweep_statistics as stats  # noqa: E402

ARMS = {"ff": ("full", "full"), "ss": ("short", "short"), "fs": ("full", "short")}
PAIRS = {"3": ("fs", "ss"), "4": ("ff", "fs")}  # frame: (full arm, short arm)
HEARD = {"full": "F", "short": "S"}
MIN_PAIRS = 40
BIN_DB = 3
PLATEAU_END_DB = 1e-6  # a plateau's right end, this far before the next bin's edge: the
# ramp rate's linear lookup draws to the next share is narrower than any reading's resolution
SAVED_S = 0.82  # the wideband full chirp's airtime less the short one's (sync.md)
KEY = ("cell", "channel", "snr_db", "seed", "call")
TRIAL = ("channel", "seed", "call")
RADIO = ("file_bytes", "dial_hz", "clock_ppm", "keying", "caller_short", "callee_short",
         "contention")


def checked(r, path, arm):
    forced = r["forced_f3_chirp"], r["forced_f4_chirp"]
    if forced != ARMS[arm]:
        raise ValueError(f"{path}: a row of arm {forced}, expected {arm}")
    for frame, chirp in zip("34", forced):
        f = f"f{frame}_"
        if r[f + "sent"] and not int(r[f + "keyed_at"] or 0) > 0:
            raise ValueError(f"{path}: frame {frame} sent with no key-down start")
        if r[f + "decoded"] == "1" and r[f + "chirp"] != HEARD[chirp]:
            raise ValueError(f"{path}: frame {frame} heard behind the other chirp")


def load(paths, arm):
    """{pair key: row} for one arm. A row of another arm, a frame heard behind the other chirp, a
    sent frame without its start, a repeated call or a reused trial voids the input."""
    rows, trials = {}, set()
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.DictReader(file, strict=True)
            if reader.fieldnames != study.HEADER + study.CHIRP_COLUMNS:
                raise ValueError(f"{path}: wrong header")
            for r in reader:
                checked(r, path, arm)
                key, trial = tuple(r[k] for k in KEY), tuple(r[k] for k in TRIAL)
                if key in rows or trial in trials:
                    raise ValueError(f"{path}: a repeated call or trial {key}")
                rows[key] = r
                trials.add(trial)
    return rows


def matched(arms):
    """The arms hold the same calls at the same radio settings, or nothing is reduced."""
    keys = {name: frozenset(rows) for name, rows in arms.items()}
    if len(set(keys.values())) != 1:
        sizes = {name: len(k) for name, k in keys.items()}
        raise ValueError(f"the arms hold different calls: {sizes}")
    for key in keys["ff"]:
        if len({tuple(rows[key][c] for c in RADIO) for rows in arms.values()}) != 1:
            raise ValueError(f"{key}: the arms' radio settings differ")


def reading_bin(reading_db):
    return BIN_DB * math.floor(reading_db / BIN_DB + 0.5)


def cells(full, short, frame, counts):
    """Each aligned pair into its cell's counts (both, full only, short only, neither); `counts`
    gathers the pairs left out and why."""
    out = defaultdict(Counter)
    f = f"f{frame}_"
    for key in sorted(full):
        a, b = full[key], short[key]
        if not a[f + "sent"] or not b[f + "sent"]:
            counts["unsent"] += 1
            continue
        if any(a[f + c] != b[f + c] for c in ("sent", "keyed_at", "reading", "chirp_reading")):
            counts["unaligned"] += 1
            continue
        counts["pairs"] += 1
        cell = (frame, a[f + "sent"], key[1], reading_bin(float(a[f + "chirp_reading"])))
        got = a[f + "decoded"] == "1", b[f + "decoded"] == "1"
        out[cell][{(True, True): "both", (True, False): "full_only",
                   (False, True): "short_only", (False, False): "neither"}[got]] += 1
    return out


def bound(c):
    return stats.clopper_pearson_upper(c["full_only"], sum(c.values()))


def monotone(bins):
    """Whether a series' qualifying cells agree that the short chirp's extra loss does not rise
    with the reading: no higher bin's exact lower limit above a lower bin's upper one."""
    lows = {b: stats.clopper_pearson_lower(c["full_only"], sum(c.values()))
            for b, c in bins.items()}
    return all(lows[j] <= bound(bins[i]) for i in bins for j in bins if j > i)


def shares(all_cells):
    """{code: (rows, why)}: rows [(bin, share)], per bin the worst series' bound, a series' bound
    at a bin the lowest of its qualifying cells at or below it, from the first bin every series of
    the code covers. No rows (and why) when a series has no qualifying cell, or its cells say its
    loss rises with the reading."""
    series = {}
    for (frame, code, channel, b), c in all_cells.items():
        bins = series.setdefault((code, frame, channel), {})
        if sum(c.values()) >= MIN_PAIRS:
            bins[b] = c
    out = {}
    for code in sorted({s[0] for s in series}):
        mine = {s[1:]: bins for s, bins in series.items() if s[0] == code}
        unmeasured = [s for s, bins in mine.items() if not bins]
        rising = [s for s, bins in mine.items() if bins and not monotone(bins)]
        if unmeasured or rising:
            out[code] = [], f"unmeasured {unmeasured}, rising {rising}"
            continue
        first = max(min(bins) for bins in mine.values())
        last = max(max(bins) for bins in mine.values())
        out[code] = [(b, max(min(bound(c) for k, c in bins.items() if k <= b)
                             for bins in mine.values()))
                     for b in range(first, last + 1, BIN_DB)], ""
    return out


def table(rows):
    """Rate's table from a code's (bin, share) rows: each share rounded up to 0.001 from its bin's
    upper edge, a plateau's right end kept before each drop."""
    out = []
    for b, share in rows:
        up = math.ceil(share * 1000 - 1e-9) / 1000
        edge = b + BIN_DB / 2
        if out and up >= out[-1][1]:
            continue
        if out:
            out.append((edge - PLATEAU_END_DB, out[-1][1]))
        out.append((edge, up))
    return out


def pays_from(points, retry_s, saved_s=SAVED_S):
    """The lowest reading the short chirp pays from, linear between points; None if never."""
    edge = saved_s / retry_s
    if points and points[0][1] < edge:
        return points[0][0]
    for (r0, s0), (r1, s1) in zip(points, points[1:]):
        if s0 >= edge > s1:
            return r0 + (r1 - r0) * (s0 - edge) / (s0 - s1)
    return None


def paired(arms):
    """Every frame's cells from its pair of arms (PAIRS), and per frame the pairs left out."""
    matched(arms)
    all_cells, counts = {}, {}
    for frame, (full, short) in PAIRS.items():
        counts[frame] = Counter()
        all_cells.update(cells(arms[full], arms[short], frame, counts[frame]))
    return all_cells, counts


def report(args):
    all_cells, counts = paired({arm: load(getattr(args, arm), arm) for arm in ARMS})
    for frame, c in counts.items():
        print(f"frame {frame} ({'/'.join(PAIRS[frame])}): {dict(c)}")
    print("frame code channel bin | pairs both full_only short_only neither | upper 95 %")
    for cell in sorted(all_cells, key=lambda k: (k[1], k[0], k[2], k[3])):
        c = all_cells[cell]
        print(f"f{cell[0]} {cell[1]} {cell[2]:8s} {cell[3]:+3d} | {sum(c.values()):4d} "
              f"{c['both']} {c['full_only']} {c['short_only']} {c['neither']} | "
              f"{100 * bound(c):.2f} %")
    for code, (rows, why) in sorted(shares(all_cells).items()):
        points = table(rows)
        print(f"{code}: " + (", ".join(f"{r:+.6f} dB {s:.3f}" for r, s in points) or why))
        start = pays_from(points, args.retry_s)
        print(f"  short pays at {args.retry_s:g} s from "
              + (f"{start:.2f} dB" if start is not None else "no reading measured"))


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for arm in ARMS:
        parser.add_argument(f"--{arm}", nargs="+", required=True)
    parser.add_argument("--retry-s", type=float, default=30.0)
    report(parser.parse_args())


if __name__ == "__main__":
    main()
