"""Verify a whole-call A/A pair on the simulator's air clock.

Run check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY. Both arms must use
the same radio settings. Recompute the terminal time independently of
the tool's timer, including the deadline for an unfinished call.
"""

from collections import Counter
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


def verdict_time(events, clock_ppm):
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


def interval_total(events, kind, size):
    intervals = []
    for event in events:
        if event["event"] != kind:
            continue
        start, end = event["file_begin"], event["file_end"]
        require(bool(start) == bool(end), "incomplete file interval")
        if start:
            intervals.append((int(start), int(end)))
    total = previous = 0
    for start, end in sorted(intervals):
        require(previous <= start < end <= size, "overlapping or invalid file intervals")
        total += end - start
        previous = end
    return total


def check_settlements(events):
    # B's two independent reports of the same burst are on the same clock.
    # Some FrameHeard events have no settlement after a disconnect or timeout.
    closed = [e for e in events if e["event"] == "settled"]
    if not closed:
        return
    verdicts = {}
    members = {}
    for e in events:
        if e["station"] != "B":
            continue
        anchor = e["chirp_at"]
        if e["event"] in ("descriptor", "descriptor_lost"):
            require(anchor and anchor not in verdicts, "missing or duplicate descriptor anchor")
            verdicts[anchor] = e["event"]
        elif e["event"] in ("decoded", "failed"):
            members.setdefault(anchor, []).append(e["sample"])
    for e in closed:
        anchor = e["chirp_at"]
        require(anchor in verdicts, "unmatched descriptor anchor")
        known = verdicts.pop(anchor) == "descriptor"
        require(bool(e["rung"]) == bool(e["epoch"]) == known, "descriptor verdict mismatch")
        times = members.get(anchor, [])
        require(times and times[-1] == e["sample"], "settlement without its last member")
        require(len(times) == int(e["decoded"]) + int(e["failed"]), "wrong member count")


def check_trace(events, call, size):
    keyed = [e for e in events if e["event"] == "data_sent"]
    verdicts = [e for e in events if e["event"] == "ack_disposition"]
    turns = [e["turn"] for e in keyed]
    require(len(set(turns)) == len(turns) and turns == [e["turn"] for e in verdicts],
            "incomplete ACK windows")
    slots = Counter(e["turn"] for e in events if e["event"] == "member")
    require(slots == {e["turn"]: int(e["slots"]) for e in keyed}, "missing members")
    a = {(e["turn"], e["rx_burst"]) for e in keyed if e["rx_burst"]}
    b = {(e["turn"], e["rx_burst"]) for e in events if e["event"] == "settled" and e["turn"]}
    require(a == b, "inconsistent burst pairing")
    check_settlements(events)
    heard = {e["sample"] for e in events if e["station"] == "B" and
             e["event"] in ("decoded", "failed", "descriptor", "descriptor_lost")}
    for event in events:
        if event["event"] in ("covered", "settled"):
            require(event["sample"] in heard, "receiver decision without a frame event")
    sent = Counter(int(e["rung"]) for e in keyed)
    histogram = " ".join(f"{rung}={sent[rung]}" for rung in sorted(sent))
    require(histogram == call["sent_rungs"], "wrong transmitted rungs")
    for kind in ("covered", "acknowledged"):
        total = interval_total(events, kind, size)
        require(int(call[kind + "_bytes"]) == total, "wrong " + kind + " bytes")
        require(int(call["delivered_bytes"]) in (0, size) and
                total >= int(call["delivered_bytes"]), "unconfirmed delivery")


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
        require({"geometry", "peak", "dial_hz", "clock_ppm", "keying", "timeout_samples"}
                <= a.keys(), "missing radio settings, rerun both arms")
        require(a["geometry"] == "wide" and a["trace"] == "call_trace" and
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
                    call["snr_db"] == a["snr_db"], "call order or seed mismatch")
            name = f"{position}-{seed}.csv"
            require((hold / name).read_bytes() == (commands / name).read_bytes(), name)
            events = rows(hold / name)
            check_trace(events, call, int(a["file_bytes"]))
            end = verdict_time(events, clock_ppm)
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
