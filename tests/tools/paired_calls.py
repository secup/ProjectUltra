"""Compare whole calls on matched channel realisations, commands minus hold.

Run paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY.
The two builds need the same settings, cells and seeds. Their events may diverge.
A cell is its A-to-B SNR, direction, B-to-A SNR and level scripts.
"""

from array import array
import csv
from functools import lru_cache
import math
from pathlib import Path
import sys


SETTINGS = ("channel", "geometry", "initial_rung", "file_bytes", "peak", "dial_hz",
            "clock_ppm", "keying", "timeout_samples", "first_seed", "seeds", "trace",
            "occupied_hz", "raw_bps", "shannon_bps")
# A cell beyond its A-to-B SNR: who sends, the B-to-A SNR and each way's level script.
CELL = ("direction", "snr_ba_db", "level_ab", "level_ba")
DRAWS = 10000  # Same whole-seed bootstrap as transfer_sweep/accounting.cpp.


def require(ok, message):
    if not ok:
        raise ValueError(message)


def rows(path):
    # One trace holds a knot per second. Long calls exceed csv's default field limit.
    previous = csv.field_size_limit(2**31 - 1)
    try:
        with path.open(encoding="utf-8", newline="") as stream:
            yield from csv.DictReader(stream)
    finally:
        csv.field_size_limit(previous)


def cell_of(row):
    # The A-to-B SNR, then CELL's values in order, each SNR as a number.
    snr, snr_ba = float(row["snr_db"]), float(row["snr_ba_db"])
    require(math.isfinite(snr) and math.isfinite(snr_ba), "invalid SNR")
    return snr, row["direction"], snr_ba, row["level_ab"], row["level_ba"]


def trace_of(call, summary):
    trace = call["level_trace"]
    ab, ba = call["level_ab"], call["level_ba"]
    if not any(level.startswith("slow-fade ") for level in (ab, ba)):
        require(trace == "none", "expected level_trace=none without slow fading")
        return trace
    require(ab == ba and trace and trace != "none", "missing or nonreciprocal slow-fade trace")
    points = trace.split()
    timeout = int(summary["timeout_samples"])
    require(len(points) == 1 + (timeout + 47999) // 48000, "wrong slow-fade duration")
    for second, point in enumerate(points):
        time, _, db = point.partition(":")
        require(time == str(second) and math.isfinite(float(db)), "invalid slow-fade knot")
    return trace


def call_values(call, summary):
    """Check the row against its own arm before comparing or scoring it."""
    for key in ("arm", "policy"):
        require(call.get(key) == summary[key], f"wrong call {key} at seed {call['seed']}")
    seconds = float(call["elapsed_s"])
    size = int(call["delivered_bytes"])
    require(size in (0, int(summary["file_bytes"])), "invalid delivery size or partial file")
    require(math.isfinite(seconds) and seconds > 0, "invalid duration")
    if call["connect_s"] == "":
        require(size == 0, "missing connect_s for delivery")
    else:
        require(0 <= float(call["connect_s"]) <= seconds, "invalid connect_s")
    return seconds, size


def load(root, arm):
    cells = {}
    for index, row in enumerate(rows(root / "summary.csv")):
        cell = cell_of(row)
        require(cell not in cells, "duplicate cell")
        require(row["arm"] == arm and row["policy"], "wrong arm or missing policy")
        require(all(row[k] for k in SETTINGS), "missing settings")
        require(int(row["file_bytes"]) > 0 and int(row["seeds"]) >= 5, "invalid plan")
        cells[cell] = (index, row, {})
    require(cells, "no cells")
    for call in rows(root / "calls.csv"):
        cell = cell_of(call)
        require(cell in cells, "unexpected cell")
        index, row, calls = cells[cell]
        seed = int(call["seed"])
        first = int(row["first_seed"])
        require(int(call["cell"]) == index, "wrong cell")
        require(call.get("geometry") == row["geometry"], "wrong call geometry")
        require(first <= seed < first + int(row["seeds"]), "unexpected seed")
        require(seed not in calls, "duplicate seed")
        seconds, size = call_values(call, row)
        rate = 8 * size / seconds
        require(math.isfinite(rate), "invalid rate")
        calls[seed] = (rate, seconds, trace_of(call, row))
    for _, row, calls in cells.values():
        require(len(calls) == int(row["seeds"]), "missing seed")
    return cells


@lru_cache(maxsize=1)
def indices(n):
    # SplitMix64 from base/splitmix64.hpp, state zero for each cell.
    # Store just the indices and reuse them across metrics and cells.
    mask = (1 << 64) - 1
    state = 0
    draws = []
    for _ in range(DRAWS):
        draw = array("Q")
        for _ in range(n):
            state = (state + 0x9E3779B97F4A7C15) & mask
            z = ((state ^ (state >> 30)) * 0xBF58476D1CE4E5B9) & mask
            z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & mask
            draw.append((z ^ (z >> 31)) % n)
        draws.append(draw)
    return draws


def estimate(values):
    n = len(values)
    draws = sorted(sum(map(values.__getitem__, draw)) / n for draw in indices(n))
    # Nearest ranks for the central 95%, as in the per-arm reports.
    return sum(values) / n, draws[DRAWS // 40 - 1], draws[DRAWS - DRAWS // 40 - 1]


def compare(hold, commands):
    left = load(hold, "hold")
    right = load(commands, "commands")
    require(left.keys() == right.keys(), "different cells")
    pairs, summaries = [], []
    for (snr, *cell), (_, a, calls_a) in left.items():
        _, b, calls_b = right[(snr, *cell)]
        for key in SETTINGS:
            require(a[key] == b[key], f"different {key} at {snr} dB, {cell}")
        require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
        rates, elapsed = [], []
        for seed in sorted(calls_a):
            rate_a, time_a, trace_a = calls_a[seed]
            rate_b, time_b, trace_b = calls_b[seed]
            require(trace_a == trace_b, f"different slow-fade trace at seed {seed}")
            rates.append(rate_b - rate_a)
            elapsed.append(time_b - time_a)
            pairs.append((snr, seed, rates[-1], elapsed[-1], *cell))
        summaries.append((snr, *(a[k] for k in SETTINGS), a["policy"], b["policy"],
                          *estimate(rates), *estimate(elapsed), *cell))
    return pairs, summaries


def write(path, fields, data):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def report(hold, commands, out):
    pairs, summaries = compare(hold, commands)
    out.mkdir()
    write(out / "pairs.csv", ("snr_db", "seed", "delta_bps", "delta_elapsed_s", *CELL), pairs)
    write(out / "summary.csv",
          ("snr_db", *SETTINGS, "hold_policy", "commands_policy", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s", *CELL), summaries)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY")
    try:
        report(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"paired_calls: {error}")
