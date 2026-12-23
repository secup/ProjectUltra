"""Report the registered fixed-start S5a comparison. No station is run here."""

import csv
from pathlib import Path
import sys
from typing import NamedTuple

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import air_samples, load, require, rows, write  # noqa: E402
from s5a import RUNGS, analyze, count  # noqa: E402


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


def sent_run(token, remaining):
    # There cannot be more DATA turns than elapsed samples. Bound the
    # decimal fields before conversion and never expand individual runs.
    code, _, length = token.partition("x")
    require(len(code) <= len(str(RUNGS[-1])) and len(length) <= len(str(remaining)),
            "oversized DATA run")
    rung, turns = count(code), count(length)
    require(rung in RUNGS and 0 < turns <= remaining, "invalid DATA run")
    return rung, turns


def crosses_unheard(rung, previous, turns, last_source, changes):
    """A sender's own walk down from an OFDM rung across to rung 3 (link.md, Timeouts and failure).

    It takes two turns unheard at the rung left, after a step of its own there or as the last
    change the epoch bound allows, two before it unconfirmed. The path does not say which words
    confirmed a change: any two before it are accepted.
    """
    return rung == 3 < previous and turns >= 2 and (last_source == "local" or changes >= 2)


def sender_moves(call):
    """Use actual DATA runs. Receiver settlements can omit or misread a burst."""
    record = call.record
    require("sent_path" in record, "missing sent_path")
    path = record["sent_path"]
    moves = dict(command_up=0, command_down=0, local_down=0)
    if not path:
        require(not (record["sent_rungs"] or record["first_sent_rung"] or call.rate),
                "missing DATA path")
        return moves
    fields = path.split(" ")
    require(len(fields) % 2 == 1, "incomplete sent_path")
    remaining = air_samples(call.elapsed_s)
    previous, turns = sent_run(fields[0], remaining)
    require(record["first_sent_rung"] == str(previous), "wrong first DATA run")
    totals = {previous: turns}
    remaining -= turns
    probation = last_source = None
    changes = 0  # that re-cut: every one with an OFDM rung at either end
    for i in range(1, len(fields), 2):
        source = fields[i]
        left = turns
        rung, turns = sent_run(fields[i + 1], remaining)
        require(rung != previous, "adjacent DATA runs on one rung")
        if source == "local":
            # On probation two unheard turns can return directly to the robust
            # rung just left. A refused re-cut can extend that run.
            require(not rung <= 3 < previous or left >= 2, "local crossing after one turn")
            require(rung == previous - 1 or rung == probation or
                    crosses_unheard(rung, previous, left, last_source, changes),
                    "invalid local drop")
        else:
            require(source == "command" and record["arm"] == "commands", "invalid move source")
        probation = previous if previous <= 3 < rung else None
        last_source = source
        changes += max(rung, previous) > 3
        if probation is not None:
            moves["command_up"] += 1
        elif rung <= 3 < previous:
            moves[source + "_down"] += 1
        totals[rung] = totals.get(rung, 0) + turns
        remaining -= turns
        previous = rung
    histogram = sorted(f"{r}={n}" for r, n in totals.items())
    require(histogram == sorted(record["sent_rungs"].split()),
            "sent_path disagrees with sent_rungs")
    return moves


def add_crossings(row, arm, calls):
    totals = dict(both_families=0, both_directions=0, command_up=0, command_down=0, local_down=0)
    for seed, call in calls.items():
        try:
            moves = sender_moves(call)
        except ValueError as error:
            raise ValueError(f"{arm} seed {seed}: {error}") from error
        up = moves["command_up"] > 0
        down = moves["command_down"] + moves["local_down"] > 0
        totals["both_families"] += up or down
        totals["both_directions"] += up and down
        for name, value in moves.items():
            totals[name] += value
    row.update({arm + "_" + name: value for name, value in totals.items()})


def report(crossings, hold, commands, target):
    require(not target.exists(), f"output already exists: {target}")
    expected = plan(crossings)
    left = collect(hold, "hold", expected)
    right = collect(commands, "commands", expected)
    results = {}
    for key in sorted(expected):
        row = analyze(left[key], right[key])
        add_crossings(row, "hold", left[key][2])
        add_crossings(row, "commands", right[key][2])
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
