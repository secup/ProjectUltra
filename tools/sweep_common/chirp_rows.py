#!/usr/bin/env python3
"""Rate's short-chirp rows for the short call's frames 3 and 4 (docs/design/rate.md, Short
chirps) from transfer_sweep outcomes of three arms over one registered set of calls
(docs/design/tools.md): ff (--frame3-chirp full --frame4-chirp full), ss (both short) and fs
(frame 3 full, frame 4 short).

A paired station comparison. Frame 3 pairs fs with ss (frame 4 asked Short in both); frame 4
pairs ff with fs (frame 3 behind the full chirp in both). The arms differ in the chirps named and
in the request bits that name them, which is the policy measured. A pair counts where both arms
sent the frame at one code, keyed it on one sample and read the same readings (the code's and the
chirp's). Every arm holds exactly the registered calls (--block, --channels) at one set of radio
settings, each trial (channel, seed, call) once.

A cell is a frame, sent code, channel and 3 dB bin of the chirp's reading (bin b holds readings
in [b - 1.5, b + 1.5)). Its bound is the exact one-sided 95 % Clopper-Pearson upper limit on the
share of pairs the full chirp decoded and the short one lost: P(Full) - P(Short) is at most that
share. Assumed, not tested: the extra loss does not rise with the reading (the short chirp is
found ever more surely), so a bin's bound holds for every reading above the bin.

Each code is tested by a fixed-sequence walk: from the highest bin where every registered series
(frame x channel) has MIN_PAIRS pairs, bins are taken downward while every series' cell has
MIN_PAIRS pairs and a bound (rounded up to SHARE_STEP) under the edge, saved / retry; the first
that fails ends it. A code stays Full if a series has no supported bin, no bin is common to all,
nothing passes, or any populated cell at or above the lowest passed bin (thin ones too) has its
exact lower limit at or above the edge. That the extra loss does not rise with the reading is an
ASSUMPTION (a bin's bound is taken to hold above it), not something the walk tests.

A passing code's row is one point: from the lowest passed bin's upper edge, a price floor, the
largest of the passed bounds and of the veto cells' lower limits, rounded up. It is not a loss
estimate. At any one retry R the row says Short only where the walk and the veto at R's edge
would both pass. The error is a nominal 5 % per code at a fixed edge, provided the component
tests stay valid conditional on the support map: a frame-3 loss in fs can thin a frame-4 cell.
Nothing holds over every retry at once, or above the measured readings.

The rows are CANDIDATES. The live policy stays Full until the SPEC matrix A/B validates each
frozen row on independent seeds (whole calls, both frames Short together), logging every
activation's retry cost and signature reading: the matrix's highest configured SNR is not the
largest reading it observes.
Usage: chirp_rows.py --ff FILE [...] --ss FILE [...] --fs FILE [...] --block SNR FIRST_SEED COUNT
       [--block ...] [--channels good moderate poor] [--retry-s 30]"""
import argparse
import csv
import math
import os
import sys
from collections import Counter, defaultdict
from fractions import Fraction

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_call as study  # noqa: E402
import sweep_statistics as stats  # noqa: E402

ARMS = {"ff": ("full", "full"), "ss": ("short", "short"), "fs": ("full", "short")}
PAIRS = {"3": ("fs", "ss"), "4": ("ff", "fs")}  # frame: (full arm, short arm)
HEARD = {"full": "F", "short": "S"}
CODES = ("224", "336")  # tx::kShortCallCodes' air bits
FRAMES = ("3", "4")
CHANNELS = ("good", "moderate", "poor")
MIN_PAIRS = 40
BIN_DB = 3
SHARE_STEP = 1e-4
SAVED_S = 0.82  # the wideband full chirp's airtime less the short one's (sync.md)
RADIO = ("file_bytes", "dial_hz", "clock_ppm", "keying", "caller_short", "callee_short",
         "contention")
FRAME_COLUMNS = ("reading", "named", "sent", "decoded", "chirp_reading", "chirp", "keyed_at")


def finite(text):
    value = float(text)
    if not math.isfinite(value):
        raise ValueError(f"a reading not finite: {text}")
    return value


def checked_frame(r, frame, chirp):
    """A frame's columns are one of the outcomes the study writes (study.cpp's addShortFrames),
    or the row is refused: all empty when it never went, else codes, flags and readings."""
    f = f"f{frame}_"
    if not r[f + "sent"]:
        if any(r[f + c] for c in FRAME_COLUMNS):
            raise ValueError(f"frame {frame} unsent with an outcome")
        return
    if (r[f + "sent"] not in CODES or r[f + "named"] not in CODES
            or r[f + "decoded"] not in ("0", "1")):
        raise ValueError(f"frame {frame}: code {r[f + 'sent']!r} named {r[f + 'named']!r}, "
                         f"decoded {r[f + 'decoded']!r}")
    finite(r[f + "reading"])
    finite(r[f + "chirp_reading"])
    if not int(r[f + "keyed_at"] or 0) > 0:
        raise ValueError(f"frame {frame} sent with no key-down start")
    heard = HEARD[chirp] if r[f + "decoded"] == "1" else ""
    if r[f + "chirp"] != heard:
        raise ValueError(f"frame {frame} heard behind {r[f + 'chirp']!r}, expected {heard!r}")


def trial(r, path, arm, channels):
    """A row's trial (channel, snr, seed, call), the row checked against its arm and the study."""
    if None in r or None in r.values():
        raise ValueError(f"{path}: wrong column count")
    forced = r["forced_f3_chirp"], r["forced_f4_chirp"]
    if forced != ARMS[arm]:
        raise ValueError(f"{path}: a row of arm {forced}, expected {arm}")
    if r["channel"] not in channels:
        raise ValueError(f"{path}: channel {r['channel']!r} not registered")
    for frame, chirp in zip(FRAMES, forced):
        checked_frame(r, frame, chirp)
    if r["f4_sent"] and r["f3_decoded"] != "1":
        raise ValueError(f"{path}: frame 4 sent after frame 3 was lost")
    return r["channel"], finite(r["snr_db"]), int(r["seed"]), int(r["call"])


def load(paths, arm, channels=CHANNELS):
    """{trial: row} for one arm; a row of another arm or one the study cannot write, or a trial
    (channel, seed, call) seen twice, whatever its SNR or label, voids the input."""
    rows, seen = {}, set()
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.DictReader(file, strict=True)
            if reader.fieldnames != study.HEADER + study.CHIRP_COLUMNS:
                raise ValueError(f"{path}: wrong header")
            for r in reader:
                key = trial(r, path, arm, channels)
                physical = key[0], key[2], key[3]
                if physical in seen:
                    raise ValueError(f"{path}: a repeated call or trial {key}")
                seen.add(physical)
                rows[key] = r
    return rows


def manifest(blocks, channels=CHANNELS):
    """The registered trials: per block (snr, first seed, count) every channel's seeds, call 0."""
    return {(ch, float(snr), seed, 0) for snr, first, count in blocks for ch in channels
            for seed in range(int(first), int(first) + int(count))}


def matched(arms, registered):
    """Every arm holds exactly the registered trials, all at one set of radio settings (the cells
    carry none of them): that set, or the input is refused."""
    for name, rows in arms.items():
        if set(rows) != registered:
            raise ValueError(f"arm {name}: {len(set(rows) - registered)} trials not registered, "
                             f"{len(registered - set(rows))} registered ones missing")
    radios = {tuple(r[c] for c in RADIO) for rows in arms.values() for r in rows.values()}
    if len(radios) != 1:
        raise ValueError(f"the trials' radio settings differ: {sorted(radios)}")
    return dict(zip(RADIO, radios.pop()))


def reading_bin(reading_db):
    """The bin holding a reading, exactly: [b - 1.5, b + 1.5) in the reading's binary value."""
    return BIN_DB * math.floor((Fraction(reading_db) + Fraction(BIN_DB, 2)) / BIN_DB)


def cells(full, short, frame, counts):
    """Each aligned pair into its cell's counts (both, full only, short only, neither); `counts`
    gathers per (frame, channel) the pairs and those left out, and why."""
    out = defaultdict(Counter)
    f = f"f{frame}_"
    for key in sorted(full):
        a, b = full[key], short[key]
        stratum = counts[frame, key[0]]
        if not a[f + "sent"] or not b[f + "sent"]:
            stratum["unsent"] += 1
            continue
        if any(a[f + c] != b[f + c] for c in ("sent", "keyed_at", "reading", "chirp_reading")):
            stratum["unaligned"] += 1
            continue
        stratum["pairs"] += 1
        cell = (frame, a[f + "sent"], key[0], reading_bin(float(a[f + "chirp_reading"])))
        got = a[f + "decoded"] == "1", b[f + "decoded"] == "1"
        out[cell][{(True, True): "both", (True, False): "full_only",
                   (False, True): "short_only", (False, False): "neither"}[got]] += 1
    return out


def paired(arms):
    """Every frame's cells from its pair of arms (PAIRS), and the per-stratum counts."""
    all_cells, counts = {}, defaultdict(Counter)
    for frame, (full, short) in PAIRS.items():
        all_cells.update(cells(arms[full], arms[short], frame, counts))
    return all_cells, counts


def pairs_of(c):
    return sum(c.values())


def bound(c):
    return stats.clopper_pearson_upper(c["full_only"], pairs_of(c))


def rounded_up(share):
    return math.ceil(share / SHARE_STEP - 1e-9) * SHARE_STEP


def positive(value, what):
    """A finite positive edge or retry: NaN fails every comparison and would pass every bin."""
    if not (math.isfinite(value) and value > 0.0):
        raise ValueError(f"{what} must be finite and positive: {value}")
    return value


def retry_seconds(text):
    """--retry-s, refused before any input is read."""
    try:
        return positive(float(text), "a retry")
    except ValueError as error:
        raise argparse.ArgumentTypeError(str(error)) from error


def certify(all_cells, code, edge, channels=CHANNELS):
    """A code's row (reading from, share), or None and why: the fixed-sequence test."""
    positive(edge, "an edge")
    series = [(frame, ch) for frame in FRAMES for ch in channels]
    mine = {(k[0], k[2], k[3]): c for k, c in all_cells.items() if k[1] == code and pairs_of(c)}
    supported = {s: {b for (f, ch, b), c in mine.items() if (f, ch) == s
                     and pairs_of(c) >= MIN_PAIRS} for s in series}
    unsupported = [s for s in series if not supported[s]]
    if unsupported:
        return None, f"unsupported {unsupported}"
    common = set.intersection(*supported.values())
    if not common:
        return None, "no bin every series supports"
    passed, b = [], max(common)
    while True:
        here = [mine.get((*s, b), Counter()) for s in series]
        if any(pairs_of(c) < MIN_PAIRS or rounded_up(bound(c)) >= edge for c in here):
            break
        passed.append(b)
        b -= BIN_DB
    if not passed:
        return None, f"bin {b:+d} fails"
    lows = {k: stats.clopper_pearson_lower(c["full_only"], pairs_of(c))
            for k, c in mine.items() if k[2] >= passed[-1]}
    contrary = sorted(k for k, low in lows.items() if low >= edge)
    if contrary:
        return None, f"contrary {contrary}"
    # The price floor: the passed bounds and the veto's lower limits, so that at any retry the
    # row says Short only where the walk and the veto at that retry's edge would both pass.
    share = rounded_up(max([bound(mine[(*s, b)]) for s in series for b in passed]
                           + list(lows.values())))
    return (passed[-1] + BIN_DB / 2, share), ""


def pays(row, retry):
    """Whether a row says Short at a `retry` of that many seconds: rate's own test
    (shortChirpPays), on the rounded price floor, so a raw limit under the edge whose floor rounds
    over it is Full."""
    return row is not None and row[1] * positive(retry, "a retry") < SAVED_S


def report(args):
    channels = tuple(args.channels)
    arms = {arm: load(getattr(args, arm), arm, channels) for arm in ARMS}
    radio = matched(arms, manifest(args.block, channels))
    print(f"radio: {radio}")
    all_cells, counts = paired(arms)
    for (frame, ch), c in sorted(counts.items()):
        print(f"frame {frame} ({'/'.join(PAIRS[frame])}) {ch}: {dict(c)}")
    print("frame code channel bin | pairs both full_only short_only neither | full decoded | "
          "upper 95 %")
    for cell in sorted(all_cells, key=lambda k: (k[1], k[0], k[2], k[3])):
        c = all_cells[cell]
        n = pairs_of(c)
        print(f"f{cell[0]} {cell[1]} {cell[2]:8s} {cell[3]:+3d} | {n:4d} {c['both']} "
              f"{c['full_only']} {c['short_only']} {c['neither']} | "
              f"{100 * (c['both'] + c['full_only']) / n:.1f} % | {100 * bound(c):.2f} %")
    edge = SAVED_S / args.retry_s
    for code in CODES:
        row, why = certify(all_cells, code, edge, channels)
        if row is None:
            print(f"{code}: full ({why})")
            continue
        verdict = "short" if pays(row, args.retry_s) else "full: its floor rounds to the edge"
        print(f"{code}: from {row[0]:+.1f} dB, price floor {row[1]:.4f}, edge {edge:.9f} at "
              f"{args.retry_s:g} s: {verdict}")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    for arm in ARMS:
        parser.add_argument(f"--{arm}", nargs="+", required=True)
    parser.add_argument("--block", nargs=3, action="append", required=True,
                        metavar=("SNR", "FIRST_SEED", "COUNT"))
    parser.add_argument("--channels", nargs="+", default=list(CHANNELS))
    parser.add_argument("--retry-s", type=retry_seconds, default=30.0)
    report(parser.parse_args(argv))


if __name__ == "__main__":
    main()
