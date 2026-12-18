"""Compare whole-call transfer speeds at the registered wideband OFDM windows.

Run window_study.py W13 W8 W4|timing-ineligible NEW_DIRECTORY.
Each input tree holds the sweep directories for one effective window.
"""

import csv
from functools import lru_cache
import math
from pathlib import Path
from statistics import fmean, stdev
import sys
from typing import NamedTuple, Optional

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import check_totals  # noqa: E402
from paired_calls import load, match, require, short_attempts, write  # noqa: E402


# Wideband study plan (tools.md). The probe seeds never enter inference.
SEEDS = range(79501, 79565)
TIMEOUT_S = 1800
CELLS = frozenset((channel, snr, size) for size in (16384, 65536)
                  for channel in ("awgn", "good", "moderate", "poor")
                  for snr in ((15,) if channel == "poor" else (10, 20)))
ALPHA = 0.05 / 2  # Two challengers, including a timing-ineligible one.
CELL_FLOOR = -0.03  # Strict lower limit on the mean log speed ratio in every cell.


def student_tail(t, df):
    """Upper tail at positive t. Substitute x = sqrt(df) tan(theta) in Student's density."""
    radius = math.hypot(t, math.sqrt(df))
    sine, cosine = t / radius, math.sqrt(df) / radius
    # The density in theta is proportional to cos(theta) ** (df - 1).
    # Integrating by parts reduces the exponent by two. Start with the
    # uniform angle for odd df, or half minus half the sine for even df.
    odd = df % 2
    tail = math.atan2(cosine, sine) / math.pi if odd else 0.5
    term = sine * cosine / math.pi if odd else sine / 2
    for k in range(odd, df, 2):
        tail -= term
        term *= cosine * cosine * (k + 1) / (k + 2)
    return tail


@lru_cache(maxsize=len(SEEDS))
def critical(df):
    """The one-sided Student quantile for the study, rounded up at the bisection limit."""
    require(1 <= df < len(SEEDS), "invalid degrees of freedom")
    lo, hi = 0.0, 1.0
    while student_tail(hi, df) > ALPHA:
        hi *= 2
    while True:
        mid = (lo + hi) / 2
        if mid == lo or mid == hi:
            return hi
        if student_tail(mid, df) > ALPHA:
            lo = mid
        else:
            hi = mid


def check_plan(cell, window):
    _, summary, calls = cell
    snr, back = float(summary["snr_db"]), float(summary["snr_ba_db"])
    key = summary["channel"], snr, int(summary["file_bytes"])
    require(key in CELLS and snr == back, f"unregistered cell {key}")
    require(short_attempts(summary) == (0, 0), f"short attempts outside window plan at {key}")
    expected = dict(geometry="wide", direction="ab", trace="station_only", initial_rung="auto",
                    level_ab="none", level_ba="none", keying="ptt", policy="provisional",
                    ofdm_window=str(window), timeout_samples=str(TIMEOUT_S * 48000))
    for name, value in expected.items():
        require(summary[name] == value, f"wrong {name} at {key}")
    require(float(summary["peak"]) == 0.5 and float(summary["clock_ppm"]) == 0 and
            float(summary["dial_hz"]) == 0, f"wrong radio settings at {key}")
    for name in ("occupied_hz", "shannon_bps"):
        require(0 < float(summary[name]) < math.inf, f"invalid {name} at {key}")
    require(sorted(calls) == list(SEEDS), f"wrong evaluation seeds at {key}")
    require("transfer_bps" in summary, f"missing transfer metric at {key}")
    for seed, call in calls.items():
        require(call.elapsed_s <= TIMEOUT_S, f"call past deadline at {key}, seed {seed}")
        # Only base/rung.hpp's current wideband catalog is in the study.
        require(call.pick is None or 1 <= call.pick <= 13, f"unknown pick at {key}, seed {seed}")
        require(all(int(item.split("=")[0]) <= 13 for item in call.record["sent_rungs"].split()),
                f"unknown transmitted rung at {key}, seed {seed}")
    records = [calls[seed].record for seed in SEEDS]
    check_totals(summary, records, math.fsum(v.elapsed_s for v in calls.values()))
    return key


def load_window(root, window):
    folders = {p.parent for p in root.rglob("summary.csv")}
    require(folders == {p.parent for p in root.rglob("calls.csv")}, "incomplete sweep")
    cells = {}
    for folder in sorted(folders):
        for cell in load(folder, "commands").values():
            key = check_plan(cell, window)
            require(key not in cells, f"duplicate window cell {key}")
            cells[key] = cell
    require(cells.keys() == CELLS, f"incomplete window {window} grid")
    return cells


def speed(call):
    size = int(call["delivered_bytes"])
    if not size:
        return 0.0
    bps = 8 * size / float(call["transfer_s"])
    require(0 < bps < math.inf, "invalid transfer rate")
    return bps


class Bound(NamedTuple):
    mean: Optional[float] = None
    se: Optional[float] = None
    df: Optional[int] = None
    lower: Optional[float] = None


def limit(mean, se, df):
    # A zero estimated variance supplies no evidence of precision.
    return Bound(mean, se, df, mean - critical(df) * se if se > 0 else None)


def cell_limit(logs):
    if len(logs) < 2:
        return Bound()
    return limit(fmean(logs), stdev(logs) / math.sqrt(len(logs)), len(logs) - 1)


def overall(grid):
    # A deletion removes the same seed from every cell where it contributed.
    # With only two joint successes, at least one deletion would leave just one.
    if any(len(cell) < 3 for cell in grid):
        return Bound()
    mean = fmean(fmean(cell.values()) for cell in grid)
    deleted = [fmean(fmean(x for s, x in cell.items() if s != seed) for cell in grid)
               for seed in SEEDS]
    centre = fmean(deleted)
    n = len(deleted)
    se = math.sqrt((n - 1) / n * math.fsum((x - centre) ** 2 for x in deleted))
    return limit(mean, se, n - 1)


def score(left, right):
    audit, matched = match(left, right, varying="ofdm_window")
    require(audit == "clean", "window study requires audited calls")
    pairs, logs = [], {}
    for seed, a, b in matched:
        x, y = speed(a.record), speed(b.record)
        if x and y:
            logs[seed] = math.log(y / x)
        pairs.append((seed, x, y, logs.get(seed)))
    lost = sum(bool(x and not y) for _, x, y, _ in pairs)
    recovered = sum(bool(y and not x) for _, x, y, _ in pairs)
    neither = len(pairs) - len(logs) - lost - recovered
    counts = len(logs), lost, recovered, neither
    rates = fmean(p[1] for p in pairs), fmean(p[2] for p in pairs)
    return pairs, logs, counts, rates, cell_limit(logs.values())


def assess(grid, cells_pass, lost):
    result = overall(grid)
    if lost:
        reason = "lost delivery"
    elif result.mean is None:
        reason = "insufficient pairs"
    elif result.lower is None:
        reason = "zero jackknife variance"
    elif not cells_pass:
        reason = "cell bound"
    elif result.lower <= 0:
        reason = "overall bound"
    else:
        reason = "eligible"
    return result, reason


class Tables:
    def __init__(self):
        self.pairs = []
        self.cells = []
        self.arms = []

    def compare(self, baseline, candidate, window):
        grid, lost, cells_pass = [], 0, True
        for key in sorted(CELLS):
            pairs, logs, counts, rates, bound = score(baseline[key], candidate[key])
            grid.append(logs)
            lost += counts[1]
            passed = bound.lower is not None and bound.lower > CELL_FLOOR
            cells_pass &= passed
            summary = baseline[key][1]
            ceilings = summary["shannon_bps"], summary["raw_bps"]
            self.pairs.extend((window, *key, *pair) for pair in pairs)
            self.cells.append((window, *key, *ceilings, *counts, *rates, *bound, int(passed)))
        result, status = assess(grid, cells_pass, lost)
        self.arms.append((window, status, result))

    def report(self, out):
        # Only exact ties prefer the smaller window.
        eligible = [(result.mean, -w) for w, status, result in self.arms if status == "eligible"]
        winner = -max(eligible)[1] if eligible else 13
        key = ("ofdm_window", "channel", "snr_db", "file_bytes")
        stats = ("mean_log_ratio", "se", "df", "lower")
        out.mkdir()
        write(out / "pairs.csv", (*key, "seed", "reference_bps", "candidate_bps", "log_ratio"),
              self.pairs)
        write(out / "cells.csv", (*key, "shannon_bps", "raw_bps", "both", "reference_only",
                                  "candidate_only", "neither", "mean_reference_bps",
                                  "mean_candidate_bps", *stats, "passes_bound"), self.cells)
        write(out / "decision.csv", ("ofdm_window", "status", *stats, "selected_window"),
              [(w, status, *result, winner) for w, status, result in self.arms])


def study(reference, eight, four, out):
    baseline = load_window(reference, 13)
    tables = Tables()
    tables.compare(baseline, load_window(eight, 8), 8)
    if four == Path("timing-ineligible"):
        tables.arms.append((4, "timing-ineligible", Bound()))
    else:
        tables.compare(baseline, load_window(four, 4), 4)
    tables.report(out)


if __name__ == "__main__":
    if len(sys.argv) != 5:
        sys.exit("usage: window_study.py W13 W8 W4|timing-ineligible NEW_DIRECTORY")
    try:
        study(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"window_study: {error}")
