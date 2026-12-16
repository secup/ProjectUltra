"""Verify a station-only A/A pair on the simulator's air clock.

Run check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY. Both arms must use
the same radio settings. Recompute the terminal time independently of
the tool's timer, including the deadline for an unfinished call.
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


# A cell beyond its A-to-B SNR, in summary.csv and calls.csv alike: who sends, the B-to-A SNR
# and each way's level script.
CELL = ("direction", "snr_ba_db", "level_ab", "level_ba")
SENDERS = {"ab": "A", "ba": "B"}


def verdict_time(events, clock_ppm, sender_station):
    # The relative clock error is shared equally, A slow and B fast for +ppm.
    half_offset = clock_ppm * 0.5e-6
    rates = {"A": 1 - half_offset, "B": 1 + half_offset}
    require(min(rates.values()) > 0, "invalid clock rate")
    sender = None
    receiver = None
    disconnect = None
    for event in events:
        sample = int(event["sample"]) / rates[event["station"]]
        kind = event["event"]
        if event["station"] == sender_station:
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


def check_delivery(events, call, summary, name):
    file_bytes = int(summary["file_bytes"])
    credit = int(call["delivered_bytes"])
    require(file_bytes > 0 and credit in (0, file_bytes), name + " invalid delivery size")
    # The logs do not say whether the received file matched the original.
    if credit == 0:
        return
    sender = SENDERS[summary["direction"]]
    peer = "B" if sender == "A" else "A"
    seen = {(row["station"], row["event"]) for row in events}
    require((sender, "file_sent") in seen and (peer, "file_received") in seen and
            not any(kind in ("call_failed", "transfer_failed") for _, kind in seen),
            name + " unconfirmed delivery")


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
        # The arms differ in the receiver's commands alone (calls.hpp); a pair whose calls are
        # identical is one where the controller never acted (the no-data fixture).
        require(a.pop("policy") == "no_receiver_commands" and b.pop("policy") == "provisional",
                "wrong policies")
        require(a == b, "different summaries")
        require({"geometry", "peak", "dial_hz", "clock_ppm", "keying", "timeout_samples",
                 *CELL} <= a.keys(), "missing radio or cell settings, rerun both arms")
        require(a["direction"] in SENDERS, "unknown direction")
        require(a["geometry"] == "wide" and a["trace"] == "station_only" and
                a["keying"] in ("ptt", "vox") and 0 < float(a["peak"]) < math.inf and
                math.isfinite(float(a["dial_hz"])), "unknown radio settings")
        timeout = int(a["timeout_samples"])
        clock_ppm = float(a["clock_ppm"])
        require(timeout > 0 and math.isfinite(clock_ppm), "invalid clocks")
        first = int(a["first_seed"])
        count = int(a["seeds"])
        require(count >= 5, "too few seeds")
        cell = calls[index:index + count]
        require(len(cell) == count, "incomplete cell")
        for seed, call in enumerate(cell, first):
            require(int(call["cell"]) == position and int(call["seed"]) == seed and
                    all(call[key] == a[key] for key in ("snr_db", *CELL, "geometry")),
                    "call order, seed or cell mismatch")
            name = f"{position}-{seed}.csv"
            require((hold / name).read_bytes() == (commands / name).read_bytes(), name)
            events = rows(hold / name)
            check_delivery(events, call, a, name)
            end = verdict_time(events, clock_ppm, SENDERS[a["direction"]])
            elapsed_samples = float(call["elapsed_s"]) * 48000
            if end is None:
                require(abs(elapsed_samples - timeout) < 0.5, name + " wrong timeout")
            else:
                require(abs(elapsed_samples - end) < 0.5, name + " idle time")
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
