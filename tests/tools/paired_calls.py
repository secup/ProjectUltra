"""Compare whole calls on matched channel realisations, commands minus hold.

Run paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY.
The two builds need the same settings, SNRs and seeds. Their events may diverge.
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
DRAWS = 10000  # Same whole-seed bootstrap as transfer_sweep/accounting.cpp.


def require(ok, message):
    if not ok:
        raise ValueError(message)


def rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        yield from csv.DictReader(stream)


def load(root, arm):
    cells = {}
    for index, row in enumerate(rows(root / "summary.csv")):
        snr = float(row["snr_db"])
        require(math.isfinite(snr) and snr not in cells, "duplicate or invalid SNR")
        require(row["arm"] == arm and row["policy"], "wrong arm or missing policy")
        require(all(row[k] for k in SETTINGS), "missing settings")
        require(int(row["file_bytes"]) > 0 and int(row["seeds"]) >= 5, "invalid plan")
        cells[snr] = (index, row, {})
    require(cells, "no cells")
    for call in rows(root / "calls.csv"):
        snr = float(call["snr_db"])
        require(snr in cells, "unexpected SNR")
        index, row, calls = cells[snr]
        seed = int(call["seed"])
        first = int(row["first_seed"])
        require(int(call["cell"]) == index, "wrong cell")
        require(first <= seed < first + int(row["seeds"]), "unexpected seed")
        require(seed not in calls, "duplicate seed")
        seconds = float(call["elapsed_s"])
        size = int(call["delivered_bytes"])
        require(size in (0, int(row["file_bytes"])), "partial file")
        require(math.isfinite(seconds) and seconds > 0, "invalid duration")
        rate = 8 * size / seconds
        require(math.isfinite(rate), "invalid rate")
        calls[seed] = (rate, seconds)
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
    require(left.keys() == right.keys(), "different SNRs")
    pairs, summaries = [], []
    for snr, (_, a, calls_a) in left.items():
        _, b, calls_b = right[snr]
        for key in SETTINGS:
            require(a[key] == b[key], f"different {key} at {snr} dB")
        require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
        rates, elapsed = [], []
        for seed in sorted(calls_a):
            rate_a, time_a = calls_a[seed]
            rate_b, time_b = calls_b[seed]
            rates.append(rate_b - rate_a)
            elapsed.append(time_b - time_a)
            pairs.append((snr, seed, rates[-1], elapsed[-1]))
        summaries.append((snr, *(a[k] for k in SETTINGS), a["policy"], b["policy"],
                          *estimate(rates), *estimate(elapsed)))
    return pairs, summaries


def write(path, fields, data):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def report(hold, commands, out):
    pairs, summaries = compare(hold, commands)
    out.mkdir()
    write(out / "pairs.csv", ("snr_db", "seed", "delta_bps", "delta_elapsed_s"), pairs)
    write(out / "summary.csv",
          ("snr_db", *SETTINGS, "hold_policy", "commands_policy", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s"), summaries)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY")
    try:
        report(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"paired_calls: {error}")
