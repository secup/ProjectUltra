"""Verify a station-only A/A pair on the simulator's nominal 48 kHz clocks.

Run check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY. Both arms must use
the same settings with zero card clock offset. A label is the only permitted
difference. Recompute the terminal time independently of the tool's timer.
"""

import csv
import math
from pathlib import Path
import sys


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def verdict_time(events):
    sender = None
    receiver = None
    disconnect = None
    for event in events:
        sample = int(event["sample"])
        kind = event["event"]
        if event["station"] == "A":
            if kind == "call_failed":
                return sample
            if kind in ("file_sent", "transfer_failed"):
                sender = sample
        elif kind == "connected":
            disconnect = None
        elif kind == "disconnected":
            disconnect = sample
        elif kind in ("file_received", "transfer_failed"):
            receiver = sample
    if receiver is None:
        receiver = disconnect
    if sender is None or receiver is None:
        return None  # An unfinished call needs the run's timeout.
    return max(sender, receiver)


def check_pair(hold, commands):
    left = rows(hold / "summary.csv")
    right = rows(commands / "summary.csv")
    require(len(left) == len(right) > 0, "missing rows")
    require((hold / "calls.csv").read_bytes() == (commands / "calls.csv").read_bytes(),
            "different call results")
    calls = rows(hold / "calls.csv")
    index = 0
    for position, (a, b) in enumerate(zip(left, right)):
        require(a.pop("arm") == "hold" and b.pop("arm") == "commands", "wrong arms")
        require(a == b and a["policy"] == "no_receiver_commands", "different summaries")
        first = int(a["first_seed"])
        count = int(a["seeds"])
        require(count >= 5, "too few seeds")
        cell = calls[index:index + count]
        require(len(cell) == count, "incomplete cell")
        for seed, call in enumerate(cell, first):
            require(int(call["cell"]) == position and int(call["seed"]) == seed and
                    call["snr_db"] == a["snr_db"], "call order or seed mismatch")
            name = f"{position}-{seed}.csv"
            require((hold / name).read_bytes() == (commands / name).read_bytes(), name)
            events = rows(hold / name)
            end = verdict_time(events)
            if end is not None:
                # A completed call ends at the later verdict, to within half a sample.
                require(abs(float(call["elapsed_s"]) * 48000 - end) < 0.5, name + " idle time")
        elapsed = sum(float(call["elapsed_s"]) for call in cell)
        bits = 8 * sum(int(call["delivered_bytes"]) for call in cell)
        require(elapsed > 0 and math.isclose(bits / elapsed, float(a["pooled_bps"])),
                "wrong pooled rate")
        failed = [call for call in cell if int(call["delivered_bytes"]) == 0]
        require(len(failed) == int(a["failures"]) and
                math.isclose(sum(float(call["elapsed_s"]) for call in failed),
                             float(a["failed_s"])), "wrong failure time")
        index += count
    require(index == len(calls), "unexpected calls")
    print(f"{index} matching whole calls, {len(left)} cells")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY")
    check_pair(Path(sys.argv[1]), Path(sys.argv[2]))
