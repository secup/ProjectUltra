#!/usr/bin/env python3
"""Rate's short-chirp rows for the short call's frames 3 and 4 (docs/design/rate.md, Short
chirps) from transfer_sweep outcomes of three arms over the same seeds (docs/design/tools.md):
ff (--frame3-chirp full --frame4-chirp full), ss (both short) and fs (frame 3 full, frame 4 short).
Frame 3 pairs ff with ss and frame 4 ff with fs, on cell, channel, SNR, seed and call. A pair
counts where both arms keyed the frame at the same sample, frame 3 from the same signature reading.
Each cell (frame, sent code, channel, 3 dB bin of the reading the chirp was named from) gives
Tango's exact paired upper bound on the frames the short chirp loses beyond the full one's. A
code's share at a bin is the worst bound of its cells with at least MIN_PAIRS pairs, and no more
than any lower bin's (the short chirp's loss does not rise with the reading), placed at the
bin's upper edge, from where it holds.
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
HEARD = {"full": "F", "short": "S"}
MIN_PAIRS = 40
BIN_DB = 3
SAVED_S = 0.82  # the wideband full chirp's airtime less the short one's (sync.md)
KEY = ("cell", "channel", "snr_db", "seed", "call")


def load(paths, arm):
    """{pair key: row} for one arm; a row of another arm, or a frame heard behind the other chirp,
    voids the input."""
    rows = {}
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.DictReader(file, strict=True)
            if reader.fieldnames != study.HEADER + study.CHIRP_COLUMNS:
                raise ValueError(f"{path}: wrong header")
            for r in reader:
                forced = r["forced_f3_chirp"], r["forced_f4_chirp"]
                if forced != ARMS[arm]:
                    raise ValueError(f"{path}: a row of arm {forced}, expected {arm}")
                for frame, chirp in zip("34", forced):
                    if r[f"f{frame}_decoded"] == "1" and r[f"f{frame}_chirp"] != HEARD[chirp]:
                        raise ValueError(f"{path}: frame {frame} heard behind the other chirp")
                key = tuple(r[k] for k in KEY)
                if key in rows:
                    raise ValueError(f"{path}: a repeated call {key}")
                rows[key] = r
    return rows


def reading_bin(reading_db):
    return BIN_DB * round(reading_db / BIN_DB)


def cells(full, short, frame, counts):
    """Each eligible pair into its cell's four counts (both, full only, short only, neither);
    `counts` gathers the pairs left out and why."""
    out = defaultdict(Counter)
    f = f"f{frame}_"
    for key in sorted(full.keys() & short.keys()):
        a, b = full[key], short[key]
        if not a[f + "sent"] or not b[f + "sent"]:
            counts["unsent"] += 1
            continue
        if a[f + "keyed_at"] != b[f + "keyed_at"] or a[f + "sent"] != b[f + "sent"] or (
                frame == "3" and a[f + "chirp_reading"] != b[f + "chirp_reading"]):
            counts["unaligned"] += 1
            continue
        counts["pairs"] += 1
        cell = (frame, a[f + "sent"], key[1], reading_bin(float(a[f + "chirp_reading"])))
        got = a[f + "decoded"] == "1", b[f + "decoded"] == "1"
        out[cell][{(True, True): "both", (True, False): "full_only",
                   (False, True): "short_only", (False, False): "neither"}[got]] += 1
    return out


def bound(c):
    return stats.tango_paired_upper(c["both"], c["full_only"], c["short_only"], c["neither"])


def rows(all_cells):
    """{code: [(reading_db, share)]}: per bin the worst qualifying cell's bound, under every lower
    bin's share, at the bin's upper edge; a point that does not lower the share is dropped."""
    worst = defaultdict(dict)
    for (frame, code, channel, b), c in all_cells.items():
        if sum(c.values()) >= MIN_PAIRS:
            worst[code][b] = max(worst[code].get(b, 0.0), bound(c))
    table = {}
    for code, bins in worst.items():
        points, share = [], 1.0
        for b in sorted(bins):
            if bins[b] < share:
                share = bins[b]
                points.append((b + BIN_DB / 2, share))
        table[code] = points
    return table


def rounded_up(points):
    """The rows as rate's table holds them: each share rounded up to 0.001, still falling."""
    out = []
    for reading, share in points:
        up = math.ceil(share * 1000 - 1e-9) / 1000
        if not out or up < out[-1][1]:
            out.append((reading, up))
    return out


def pays_from(points, retry_s, saved_s=SAVED_S):
    """The lowest reading the short chirp pays from, linear between points; None if never."""
    edge = saved_s / retry_s
    for (r0, s0), (r1, s1) in zip(points, points[1:]):
        if s0 >= edge > s1:
            return r0 + (r1 - r0) * (s0 - edge) / (s0 - s1)
    return points[0][0] if points and points[0][1] < edge else None


def report(args):
    arms = {arm: load(getattr(args, arm), arm) for arm in ARMS}
    all_cells, counts = {}, {}
    for frame, other in (("3", "ss"), ("4", "fs")):
        counts[frame] = Counter()
        all_cells.update(cells(arms["ff"], arms[other], frame, counts[frame]))
    for frame, c in counts.items():
        print(f"frame {frame}: {dict(c)}")
    print("frame code channel bin | pairs both full_only short_only neither | upper 95 %")
    for cell in sorted(all_cells, key=lambda k: (k[1], k[0], k[2], k[3])):
        c = all_cells[cell]
        print(f"f{cell[0]} {cell[1]} {cell[2]:8s} {cell[3]:+3d} | {sum(c.values()):4d} {c['both']} "
              f"{c['full_only']} {c['short_only']} {c['neither']} | {100 * bound(c):.2f} %")
    for code, points in sorted(rows(all_cells).items()):
        table = rounded_up(points)
        print(f"{code}: " + ", ".join(f"{r:+.1f} dB {s:.3f}" for r, s in table))
        start = pays_from(table, args.retry_s)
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
