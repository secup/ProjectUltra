#!/usr/bin/env python3
"""Measure and fit the OFDM rungs' curves (docs/design/rate.md, The reading's own anchors).

  fit_rung_curves.py run SWEEP DIR [--band wide|narrow] [--seed N] [--jobs N]  held calls
  fit_rung_curves.py fit DIR [DIR ...]  the tables of src/rate/ofdm_anchors.hpp

`run` holds calls at each rung on AWGN around its threshold and at up to four levels each on Good,
Moderate and Poor, none above the sweep's 25 dB: 880 calls wideband, about 1,050 at 500 Hz. `fit`
pools finished runs of one setting and different seeds, and takes a member as decoded only if it
decoded alone.
"""

import argparse
import collections
import csv
import itertools
import math
import pathlib
import statistics
import subprocess
import sys

# A band's calls. centre: where a held call loses about half its members on AWGN, dial dB (only the
# levels follow from it). At 500 Hz a burst has two members, one of them its last: a call runs its
# whole time on a file it cannot finish.
BANDS = {
    "wide": {
        "centre": {4: 1.6, 5: 5.0, 6: 7.1, 7: 8.4, 8: 11.3, 9: 13.6, 10: 15.0, 11: 17.8, 12: 19.6,
                   13: 21.6},
        "awgn": (-0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0, 1.5),
        "call": ("--geometry", "wide", "--file-bytes", "6000", "--timeout-s", "150")},
    "narrow": {
        "centre": {4: -7.0, 5: -3.0, 6: -1.0, 7: 0.9, 8: 3.0, 9: 6.2, 10: 7.2, 11: 10.8, 12: 12.8,
                   13: 14.9},
        "awgn": (-1.0, -0.75, -0.5, -0.25, 0.0, 0.25, 0.5, 0.75, 1.0),
        "call": ("--geometry", "narrow", "--if-filter", "1250,1750", "--file-bytes", "60000",
                 "--timeout-s", "400")}}
RUNGS = range(4, 14)
FADING_DB = (2, 5, 8, 11)
SWEEP_DB = 25.0  # the sweep's own top
FADING = ("good", "moderate", "poor")
LN9 = math.log(9.0)


def run(sweep, out, band, first_seed, jobs):
    out.mkdir()
    for rung, centre in BANDS[band]["centre"].items():
        for channel in ("awgn", *FADING):
            offsets = BANDS[band]["awgn"] if channel == "awgn" else FADING_DB
            levels = [centre + d for d in offsets if centre + d <= SWEEP_DB]
            command = [sweep, "--arm", "hold", "--rung", str(rung), "--fading", channel,
                       "--snr-db", ",".join(f"{x:.2f}" for x in levels), "--seeds", "5",
                       "--seed", str(first_seed), *BANDS[band]["call"], "--dial-hz", "7.3",
                       "--jobs", str(jobs), "--readings", "1",
                       "--out", str(out / f"{rung}-{channel}")]
            done = subprocess.run(command, capture_output=True, text=True, check=False)
            if done.returncode not in (0, 3):  # 3: a held rung that did not deliver every file
                sys.exit(f"{' '.join(command)}\n{done.stderr[-500:]}")


def rows_of(path):
    try:
        with open(path, newline="") as rows:
            return list(csv.DictReader(rows))
    except OSError as error:
        sys.exit(f"{path}: {error.strerror}")


# What a pooled member's odds may depend on, a summary row's: the same in every run of a fit.
SETTINGS = ("geometry", "peak", "dial_hz", "clock_ppm", "keying", "timeout_samples", "file_bytes",
            "ofdm_window", "caller_short", "callee_short")
# A plain hold's: the rung and both directions' SNR stay as given for the whole call.
HELD = {"arm": "hold", "policy": "no_receiver_commands", "direction": "ab", "level_ab": "none",
        "level_ba": "none", "audit_invalid": "0"}


def held_calls(out, rung, channel):
    """({(cell, seed): level}, settings) of one finished sweep whose air audit is clean."""
    summary, calls = rows_of(out / "summary.csv"), rows_of(out / "calls.csv")
    if not summary:
        sys.exit(f"{out}: an unfinished sweep")
    expected = collections.Counter()
    for cell, row in enumerate(summary):
        failed = [name for name in row if name.startswith("audit_") and name.endswith("_failures")]
        asked = {**HELD, "initial_rung": str(rung), "channel": channel,
                 "snr_ba_db": row["snr_db"], "audit_calls": row["seeds"],
                 **dict.fromkeys(failed, "0")}
        for name, value in asked.items():
            if row[name] != value:
                sys.exit(f"{out}: not a clean call held at rung {rung} on {channel}: "
                         f"{name} {row[name]}")
        first = int(row["first_seed"])
        expected.update((cell, seed, float(row["snr_db"]))
                        for seed in range(first, first + int(row["seeds"])))
    settings = {tuple(row[name] for name in SETTINGS) for row in summary}
    if len(settings) != 1:
        sys.exit(f"{out}: calls of different settings")
    named = [(int(row["cell"]), int(row["seed"]), float(row["snr_db"])) for row in calls]
    if collections.Counter(named) != expected:
        sys.exit(f"{out}: its calls are not its summary's")
    return {(cell, seed): level for cell, seed, level in named}, settings.pop()


def readings(runs):
    """{rung: {channel: {level: [(x_db, decoded alone)]}}}, a held call's members at its rung
    but each burst's last. Refuses runs that cannot be pooled: other settings, or a call twice."""
    data, settings = {}, set()
    for rung, channel in itertools.product(RUNGS, ("awgn", *FADING)):
        levels = data.setdefault(rung, {}).setdefault(channel, {})
        pooled = set()
        for out in (run / f"{rung}-{channel}" for run in runs):
            calls, setting = held_calls(out, rung, channel)
            settings.add(setting)
            if len(settings) != 1:
                sys.exit(f"{out}: other settings than the runs before it")
            given = [(level, seed) for (_, seed), level in calls.items()]
            if len(set(given)) != len(given) or not pooled.isdisjoint(given):
                sys.exit(f"{out}: a call given twice")
            pooled.update(given)
            for row in rows_of(out / "readings.csv"):
                call = int(row["cell"]), int(row["seed"])
                if call not in calls:
                    sys.exit(f"{out}: a reading of no call")
                # A burst's last member may be decoded with its copies at once (rx.md, An OFDM
                # member's copies): whether it decodes alone is then never tried.
                if int(row["rung"]) == rung and row["last"] == "0":
                    levels.setdefault(calls[call], []).append(
                        (float(row[f"x_db_r{rung}"]), row["alone"] == "1"))
    return data


def logistic(points):
    """The 50 % and 10 % loss points of a weighted logistic fit to (x, decoded, weight)."""
    held = [x for x, decoded, _ in points if decoded]
    lost = [x for x, decoded, _ in points if not decoded]
    if not held or not lost:
        sys.exit("a curve needs members that decoded and members that did not")
    if min(held) >= max(lost):  # no overlap, one x included: any slope fits
        sys.exit("a curve's decoded and lost members do not overlap")
    total = sum(w for *_, w in points)
    centre = sum(x * w for x, _, w in points) / total
    a = b = 0.0
    for _ in range(100):
        g0 = g1 = h00 = h01 = h11 = 0.0
        for x, decoded, w in points:
            z = max(-35.0, min(35.0, a + b * (x - centre)))
            p = 1.0 / (1.0 + math.exp(-z))
            error, curve = w * (decoded - p), w * p * (1.0 - p) + 1e-12
            g0 += error
            g1 += error * (x - centre)
            h00 += curve
            h01 += curve * (x - centre)
            h11 += curve * (x - centre) ** 2
        det = h00 * h11 - h01 * h01
        da, db = (h11 * g0 - h01 * g1) / det, (h00 * g1 - h01 * g0) / det
        step = min(1.0, 2.0 / max(abs(da), abs(db) / 4.0, 1e-9))
        a, b = a + step * da, b + step * db
        if abs(da) + abs(db) < 1e-8:
            break
    else:
        sys.exit("a curve's fit does not converge")
    if b <= 0.0:
        sys.exit("a curve does not rise with the reading")
    return centre - a / b, centre + (LN9 - a) / b


def member_curve(channels):
    """One curve over one member's reading, the channels weighted alike."""
    points = []
    for levels in channels.values():
        members = [m for level in levels.values() for m in level]
        if not members:
            sys.exit("a channel without a member")
        points += [(x, decoded, 1000.0 / len(members)) for x, decoded in members]
    return logistic(points)


def steady_curve(levels):
    """AWGN: every member at its level's mean reading; and one reading's variance there."""
    points, variances = [], []
    for members in levels.values():
        if len(members) <= 20:
            continue
        middle = statistics.median(x for x, _ in members)
        spread = 1.4826 * statistics.median(abs(x - middle) for x, _ in members)
        kept = [(x, d) for x, d in members if abs(x - middle) < 5.0 * max(spread, 0.1)]
        mean = statistics.fmean(x for x, _ in kept)
        points += [(mean, decoded, 1.0) for _, decoded in kept]
        variances.append(statistics.pvariance([x for x, _ in kept]))
    if len(variances) < 2:
        sys.exit("a steady curve needs two levels of more than 20 members")
    return *logistic(points), statistics.median(variances)


def fit(runs):
    print("rung members | member 50 % 10 % | steady 50 % 10 % | variance")
    count = 0
    for rung, channels in readings(runs).items():
        members = sum(len(level) for levels in channels.values() for level in levels.values())
        count += members
        a, b = member_curve(channels)
        c, d, noise = steady_curve(channels["awgn"])
        print(f"{rung:4} {members:7} | {a:7.3f} {b:7.3f} | {c:6.2f} {d:6.2f} | {noise:.2f}")
    print(f"{count} members")


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    measure = commands.add_parser("run")
    measure.add_argument("sweep")
    measure.add_argument("dir", type=pathlib.Path)
    measure.add_argument("--band", choices=BANDS, default="wide")
    measure.add_argument("--seed", type=int, default=23000201)
    measure.add_argument("--jobs", type=int, default=5)
    commands.add_parser("fit").add_argument("dirs", type=pathlib.Path, nargs="+")
    options = parser.parse_args()
    if options.command == "run":
        run(options.sweep, options.dir, options.band, options.seed, options.jobs)
    else:
        fit(options.dirs)


if __name__ == "__main__":
    main()
