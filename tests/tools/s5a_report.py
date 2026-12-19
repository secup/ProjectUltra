"""Report the registered fixed-start S5a comparison. No station is run here."""

import csv
from pathlib import Path
import sys
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import load, require, rows, write  # noqa: E402
from s5a import analyze  # noqa: E402


CHANNELS = ("awgn", "good", "moderate", "poor")
STEP = "0:0 60:0 70:-20 190:-20 200:0"
TIMEOUT = 1800


class Cell(NamedTuple):
    channel: str
    snr_db: float
    initial_rung: int
    file_bytes: int
    level: str

    def seeds(self):
        count = 5 if self.channel == "awgn" and not self.level.startswith("slow-fade ") else 20
        return range(76101, 76101 + count)


def base_plan():
    """The five sets in docs/study/s5a. A fade's reference uses ordinary stationary seeds."""
    for channel in CHANNELS:
        for snr in (5, 10, 15, 20, 25):
            yield Cell(channel, snr, 4, 65536, "none")
            if snr >= 15:
                yield Cell(channel, snr, 13, 65536, "none")
            if snr in (10, 20):
                yield Cell(channel, snr, 4, 1024, "none")
        if channel != "poor":
            yield Cell(channel, 20, 4, 65536, STEP)
    for channel, snr, sigma in (("awgn", 10, 3), ("awgn", 15, 3), ("good", 10, 3),
                                ("good", 20, 3), ("good", 15, 6)):
        yield Cell(channel, snr, 4, 65536, f"slow-fade {sigma}:60")


def key_of(row, level):
    return Cell(row["channel"], float(row["snr_db"]), int(row["initial_rung"]),
                int(row["file_bytes"]), level)


def plan(path):
    # Extra fixed starts must be registered separately. Never infer them from observed results.
    cells = set(base_plan())
    starts = set()
    for row in rows(path):
        require(set(row) == set(Cell._fields), "wrong crossing plan fields")
        key = key_of(row, row["level"])
        require(key.channel in CHANNELS and -12 <= key.snr_db <= 25 and
                1 <= key.initial_rung <= 13 and 1 <= key.file_bytes <= (1 << 24) - 8 and
                key.level in ("none", STEP), f"invalid crossing cell {key}")
        require(key not in cells, f"duplicate planned cell {key}")
        cells.add(key)
        starts.add(key.initial_rung <= 3)
    require(len(starts) == 2, "supply registered crossing cases starting on both waveforms")
    return cells


def check_cell(cell):
    _, row, calls = cell
    key = key_of(row, row["level_ab"])
    expected = dict(direction="ab", keying="ptt", level_ba=key.level, caller_short="0",
                    callee_short="0", ofdm_window="13", timeout_samples=str(TIMEOUT * 48000))
    for field, value in expected.items():
        require(row[field] == value, f"wrong {field} at {key}")
    require(float(row["snr_ba_db"]) == key.snr_db and float(row["peak"]) == 0.5 and
            float(row["clock_ppm"]) == float(row["dial_hz"]) == 0, f"wrong radio at {key}")
    require(float(row["occupied_hz"]) == 2765.625, f"wrong bandwidth at {key}")
    require(sorted(calls) == list(key.seeds()), f"wrong seeds at {key}")
    return key


def collect(root, arm, expected):
    cells = {}
    for directory in sorted(root.iterdir()):
        require(directory.is_dir(), f"expected one directory per invocation under {root}")
        require({p.name for p in directory.iterdir()} == {"summary.csv", "calls.csv"},
                f"expected only the two sweep tables in {directory}")
        for cell in load(directory, arm).values():
            key = check_cell(cell)
            require(key in expected, f"unregistered {arm} cell {key}")
            require(key not in cells, f"duplicate {arm} cell {key}")
            cells[key] = cell
    require(cells.keys() == expected, f"missing {arm} cells {sorted(expected - cells.keys())}")
    return cells


def annotate(results):
    """H is investigated only against the matching stationary case. Floors never qualify."""
    for key, result in results.items():
        result["h_investigation"] = False
        if key.level.startswith("slow-fade ") and result["mean_delta_bps"] < 0:
            stationary = results[key._replace(level="none")]
            result["h_investigation"] = (result["verdict"] != "floor" and
                                         stationary["verdict"] == "no_regression")
    deltas = [r["mean_delta_bps"] for r in results.values() if r["verdict"] != "floor"]
    worst = min(deltas, default=None)
    for result in results.values():
        result["worst_delta"] = result["verdict"] != "floor" and result["mean_delta_bps"] == worst


def both_families(calls):
    """A histogram establishes use of both families, without ordering later switches."""
    count = 0
    for call in calls.values():
        sent = call.record["sent_rungs"].split()
        families = {int(entry.partition("=")[0]) <= 3 for entry in sent}
        count += len(families) == 2
    return count


def report(crossings, hold, commands, target):
    require(not target.exists(), f"output already exists: {target}")
    expected = plan(crossings)
    left = collect(hold, "hold", expected)
    right = collect(commands, "commands", expected)
    results = {}
    for key in sorted(expected):
        row = analyze(left[key], right[key])
        row["hold_both_families"] = both_families(left[key][2])
        row["commands_both_families"] = both_families(right[key][2])
        results[key] = row
    annotate(results)
    fields = tuple(next(iter(results.values())))
    ceilings = ("shannon_bps", "raw_bps", "occupied_hz")
    write(target, (*ceilings, *Cell._fields, *fields),
          [(*(left[k][1][name] for name in ceilings), *k, *(row[f] for f in fields))
           for k, row in results.items()])


if __name__ == "__main__":
    if len(sys.argv) != 5:
        sys.exit("usage: s5a_report.py CROSSINGS.csv HOLD COMMANDS NEW_REPORT.csv")
    try:
        report(*map(Path, sys.argv[1:]))
    except (OSError, ValueError, OverflowError, KeyError, TypeError, csv.Error) as error:
        sys.exit(f"s5a_report: {error}")
