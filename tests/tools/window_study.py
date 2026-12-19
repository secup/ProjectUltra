"""Compare whole-call transfer speeds at the registered wideband OFDM windows.

Run window_study.py W13 W8 W4|timing-ineligible NEW_DIRECTORY.
Each input tree holds the sweep directories for one effective window.
"""

from collections import Counter
import csv
from functools import lru_cache
import math
from pathlib import Path
from statistics import fmean, stdev
import sys
from typing import NamedTuple, Optional

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import (card_rates, check_delivery, check_start, check_totals,  # noqa: E402
                             check_transfer, verdict_time)
from paired_calls import (CATEGORIES, air_samples, audit_status, load, match, require,  # noqa: E402
                          rows, short_attempts, write)


# Wideband study plan (tools.md). The probe seeds never enter inference.
SEEDS = range(79501, 79565)
TIMEOUT_S = 1800
CELLS = frozenset((channel, snr, size) for size in (16384, 65536)
                  for channel in ("awgn", "good", "moderate", "poor")
                  for snr in ((15,) if channel == "poor" else (10, 20)))
ALPHA = 0.05 / 2  # Two challengers, including a timing-ineligible one.
CELL_FLOOR = -0.03  # Strict lower limit on the mean log speed ratio in every cell.
SAMPLE_RATE = 48000  # Simulator air clock. The registered plan has two synchronous cards.
# The public station events in transfer_sweep/trace.cpp and DATA charges in air_cost.cpp.
EVENTS = frozenset("""
    calling connected call_failed disconnected sent decoded failed descriptor descriptor_lost
    file_sent file_received transfer_failed ack_answered ack_missed ack_rejected ack_late
    data_sent control_sent peer_identified render_late duty_exceeded duty_cleared key_down_too_long
""".split())
DATA = {"data_head", "duplicate", "useful", "redundant", "refused", "deaf", "lost"}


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
                    ofdm_window=str(window), timeout_samples=str(TIMEOUT_S * SAMPLE_RATE))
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
    require(audit_status(summary, (v.elapsed_s for v in calls.values())) == "clean",
            "window study requires audited calls")
    return key


class Burst(NamedTuple):
    end: int
    rung: str
    connected: int
    retired: Optional[int] = None


def station_events(path):
    # trace.cpp's station_only records. Poll order need not be sample order across cards.
    events = list(rows(path))
    seen = Counter()
    connected = {}
    bursts = []
    retiring = None
    for event in events:
        at = int(event["sample"])
        station, kind = event["station"], event["event"]
        require(station in ("A", "B") and kind in EVENTS and at >= 0 and
                not any(event[k] for k in ("epoch", "file_begin", "file_end")),
                path.name + " invalid station event")
        require(bool(event["rung"]) == (kind in ("data_sent", "descriptor")),
                path.name + " invalid station rung")
        seen[station, kind] += 1
        if kind in ("calling", "call_failed", "file_sent", "data_sent"):
            require(station == "A", path.name + " wrong sender")
        if kind == "file_received":
            require(station == "B", path.name + " wrong receiver")
        if kind == "connected":
            require(station not in connected, path.name + " duplicate connection")
            connected[station] = at
        if kind == "disconnected":
            connected.pop(station, None)
        if station == "A" and kind == "transfer_failed" and station in connected:
            retiring = (connected[station], at)
        if kind == "data_sent" and retiring is not None:
            # A committed job can finish after hang-up. Only the air timeline
            # can show whether it began while the sender was still active.
            up, failed = retiring
            require(up < failed <= at and (not bursts or bursts[-1].retired is None),
                    path.name + " invalid retiring DATA report")
            bursts.append(Burst(at, event["rung"], up, failed))
        elif kind in ("file_sent", "file_received", "data_sent"):
            require(station in connected and connected[station] < at,
                    path.name + " transfer without connection")
            if kind == "data_sent":
                bursts.append(Burst(at, event["rung"], connected[station]))
        if kind in ("file_sent", "file_received", "transfer_failed", "call_failed", "calling"):
            require(seen[station, kind] == 1, path.name + " duplicate " + kind)
    require(seen["A", "calling"] == 1 and seen["A", "connected"] + seen["A", "call_failed"] <= 1,
            path.name + " missing or duplicate setup")
    for station, end in (("A", "file_sent"), ("B", "file_received")):
        require(seen[station, end] + seen[station, "transfer_failed"] +
                seen[station, "call_failed"] <= 1, path.name + " contradictory verdicts")
    return events, bursts


def check_station(path, call):
    name, record = path.name, call.record
    events, bursts = station_events(path)
    rates = card_rates(0)
    check_start(events, record, "A", rates, name)
    credit = int(record["delivered_bytes"])
    check_delivery(events, credit, "A", name)
    check_transfer(events, record, "A", rates, name)
    kinds = {e["event"] for e in events}
    require(credit or not {"file_received", "file_sent"}.issubset(kinds),
            name + " zero credit despite delivery verdicts")
    end = verdict_time(events, rates, "A")
    expected = TIMEOUT_S * SAMPLE_RATE if end is None else end
    require(abs(call.elapsed_s * SAMPLE_RATE - expected) < 0.5, name + " wrong elapsed time")
    counts = Counter(b.rung for b in bursts)
    reported = {r: int(n) for r, n in (x.split("=") for x in record["sent_rungs"].split())}
    require(counts == reported, name + " wrong DATA histogram")
    return bursts


def check_timeline(path, elapsed, bursts, totals):
    # The zero-offset cards report DATA ends on the same clock as the air slices.
    # Several member and radio slices can describe a single burst.
    end, rung = 0, ""
    observed = []
    for row in rows(path):
        start, stop = int(row["start"]), int(row["end"])
        category = row["category"]
        require(start == end and start < stop <= elapsed and category in CATEGORIES and
                row["station"] in ("", "A", "B", "AB") and row["detail"] and
                row["kind"] in ("", "control", "DATA", "ACK") and
                bool(row["rung"]) == (row["kind"] == "DATA"),
                path.name + " invalid air slice")
        data = category in DATA
        require(data == (row["kind"] == "DATA" and category != "late"),
                path.name + " wrong DATA category")
        if rung and not data:
            observed.append((end, rung))
        if data and not rung:
            require(len(observed) < len(bursts), path.name + " DATA differs from station log")
            burst = bursts[len(observed)]
            require(start >= burst.connected, path.name + " DATA before connection")
            require(burst.retired is None or start < burst.retired,
                    path.name + " DATA started after retirement")
        if data:
            require(row["station"] == "A" and row["rung"] and (not rung or rung == row["rung"]),
                    path.name + " invalid DATA")
        end, rung = stop, row["rung"] if data else ""
        totals[category] += stop - start
    require(end == elapsed, path.name + " incomplete timeline")
    if rung:
        observed.append((end, rung))
    require(observed == [(b.end, b.rung) for b in bursts], path.name + " DATA differs from station log")


def check_evidence(folder, cell):
    index, summary, calls = cell
    totals = Counter()
    for seed, call in calls.items():
        path = folder / f"{index}-{seed}.csv"
        bursts = check_station(path, call)
        check_timeline(folder / ("timeline-" + path.name), air_samples(call.elapsed_s),
                       bursts, totals)
    for category in CATEGORIES:
        require(totals[category] == int(summary[f"audit_{category}_samples"]),
                f"{folder} cell {index} inconsistent {category} airtime")


def load_window(root, window):
    folders = {}
    for path in root.rglob("*.csv"):
        if path.is_file():
            folders.setdefault(path.parent, set()).add(path.name)
    cells = {}
    tables = {"summary.csv", "calls.csv"}
    for folder, actual in sorted(folders.items()):
        if not tables.intersection(actual):
            require(not any(name.startswith("timeline-") or name.split("-")[0].isdecimal()
                            for name in actual), f"{folder} orphaned traces")
            continue
        require(tables <= actual, f"{folder} incomplete sweep")
        sweep = load(folder, "commands")
        expected = tables.copy()
        for cell in sweep.values():
            key = check_plan(cell, window)
            require(key not in cells, f"duplicate window cell {key}")
            cells[key] = cell
            for seed in SEEDS:
                expected.update((f"{cell[0]}-{seed}.csv", f"timeline-{cell[0]}-{seed}.csv"))
        difference = expected ^ actual
        require(not difference, f"{folder} missing or stale trace: {min(difference, default='')}")
        for cell in sweep.values():
            check_evidence(folder, cell)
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
