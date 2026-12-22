"""Verify a station-only A/A pair on the simulator's air clock.

Run check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY. Both arms must use
the same radio settings. Recompute the terminal time independently of
the tool's timer, including the deadline for an unfinished call.
"""

from itertools import zip_longest
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import (CELL, audit_status, call_values, require, rows as read_rows,  # noqa: E402
                          trace_of)


def rows(path):
    return list(read_rows(path))


SENDERS = {"ab": "A", "ba": "B"}


def card_rates(clock_ppm):
    # The relative clock error is shared equally, A slow and B fast for +ppm.
    half_offset = clock_ppm * 0.5e-6
    rates = {"A": 1 - half_offset, "B": 1 + half_offset}
    require(min(rates.values()) > 0, "invalid clock rate")
    return rates


def verdict_time(events, rates, sender_station):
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


def first_burst(events, sender):
    """The end of a first burst: the sender's first DATA key-down, reported before its
    connection. None where the call connected first. The log has no key-down's start."""
    for row in events:
        if row["station"] == sender and row["event"] in ("connected", "data_sent"):
            return int(row["sample"]) if row["event"] == "data_sent" else None
    return None


def check_start(events, call, sender, rates, name):
    # The answerer can connect even if its reply is lost. Only the caller's
    # own event establishes that it received the answer.
    at = next((int(row["sample"]) for row in events
               if row["station"] == sender and row["event"] == "connected"), None)
    require((at is not None) == bool(call["connect_s"]), name + " caller connection disagrees")
    if at is not None and first_burst(events, sender) is None:
        require(abs(float(call["connect_s"]) * 48000 - at / rates[sender]) < 0.5,
                name + " wrong connection time")
    if "first_sent_rung" in call:
        first = next((row["rung"] for row in events
                      if row["station"] == sender and row["event"] == "data_sent"), "")
        require(first == call["first_sent_rung"], name + " first DATA rung disagrees with log")


def check_transfer(events, call, sender, rates, name):
    # After the delivery check: the sender's own Connected to its FileSent, the span
    # goodputBps reports. A first burst starts it before the connection, at the end of
    # connect_s, before that key-down's end.
    if not call.get("transfer_s"):
        return
    def first(kind):
        return next((int(row["sample"]) for row in events
                     if row["station"] == sender and row["event"] == kind), None)
    at, sent = first("connected"), first("file_sent")
    require(at is not None and sent is not None, name + " transfer span without its events")
    burst = first_burst(events, sender)
    if burst is not None:
        at = float(call["connect_s"]) * 48000 * rates[sender]
        require(0 < at < burst < sent, name + " transfer starts outside its first burst")
    require(abs(float(call["transfer_s"]) * 48000 - (sent - at) / rates[sender]) < 1,
            name + " wrong transfer span")


def check_delivery(events, credit, sender, name):
    # The logs do not say whether the received file matched the original.
    if credit == 0:
        return
    peer = "B" if sender == "A" else "A"
    seen = {(row["station"], row["event"]) for row in events}
    require((sender, "file_sent") in seen and (peer, "file_received") in seen and
            not any(kind in ("call_failed", "transfer_failed") for _, kind in seen),
            name + " unconfirmed delivery")


def measurements(row):
    # The A/A fixture differs only in the two labels identifying the arm.
    return {key: value for key, value in row.items() if key not in ("arm", "policy")}


def check_settings(a, b):
    require(a["arm"] == "hold" and b["arm"] == "commands", "wrong arms")
    require(a["policy"] == "no_receiver_commands" and b["policy"] == "provisional",
            "wrong policies")
    require(measurements(a) == measurements(b), "different summaries")
    require({"geometry", "peak", "dial_hz", "clock_ppm", "keying", "timeout_samples",
             "ofdm_window", *CELL} <= a.keys(), "missing radio or cell settings, rerun both arms")
    require(a["direction"] in SENDERS, "unknown direction")
    require(a["geometry"] == "wide" and a["trace"] == "station_only" and
            a["keying"] in ("ptt", "vox") and 0 < float(a["peak"]) < math.inf and
            math.isfinite(float(a["dial_hz"])), "unknown radio settings")
    timeout = int(a["timeout_samples"])
    clock_ppm = float(a["clock_ppm"])
    require(timeout > 0 and math.isfinite(clock_ppm), "invalid clocks")
    require(int(a["file_bytes"]) > 0 and int(a["seeds"]) >= 5, "invalid plan")
    return timeout, card_rates(clock_ppm), SENDERS[a["direction"]]


def check_logs(hold, commands, name, logged, audited):
    # The public ACK verdict omits the command. The timeline records the word
    # even when both calls end before the sender can use it on another burst.
    for filename, expected in ((name, logged), ("timeline-" + name, logged and audited)):
        a, b = hold / filename, commands / filename
        require(a.is_file() == b.is_file() == expected, filename + " inconsistent logs")
        if expected:
            with a.open("rb") as left, b.open("rb") as right:
                require(all(x == y for x, y in zip_longest(left, right)), filename)


def transfer_bps(cell):
    """The delivered bits over the delivered calls' summed transfer spans; None without one."""
    delivered = [call for call in cell if int(call["delivered_bytes"]) != 0]
    span = sum(float(call["transfer_s"]) for call in delivered)
    return 8 * sum(int(call["delivered_bytes"]) for call in delivered) / span if delivered else None


def check_totals(summary, cell, elapsed):
    bits = 8 * sum(int(call["delivered_bytes"]) for call in cell)
    require(elapsed > 0 and math.isclose(bits / elapsed, float(summary["pooled_bps"])),
            "wrong pooled rate")
    # Sweeps before the transfer span have neither column.
    require(("transfer_bps" in summary) == all("transfer_s" in call for call in cell),
            "transfer columns disagree")
    if "transfer_bps" in summary:
        rate = transfer_bps(cell)
        require(summary["transfer_bps"] == "" if rate is None else
                math.isclose(rate, float(summary["transfer_bps"])), "wrong transfer rate")
    failed = [call for call in cell if int(call["delivered_bytes"]) == 0]
    require(len(failed) == int(summary["failures"]) and
            math.isclose(sum(float(call["elapsed_s"]) for call in failed),
                         float(summary["failed_s"])), "wrong failure time")


def check_pair(hold, commands):
    left = rows(hold / "summary.csv")
    right = rows(commands / "summary.csv")
    require(len(left) == len(right) > 0, "missing rows")
    calls = rows(hold / "calls.csv")
    other = rows(commands / "calls.csv")
    require(len(calls) == len(other), "different call counts")
    # --timeline applies to the entire plan. A partial copy can omit even the
    # first seed on both sides, so look for any scheduled station log.
    logged = any((hold / f"{int(c['cell'])}-{int(c['seed'])}.csv").is_file() for c in calls)
    index = 0
    statuses = set()
    for position, (a, b) in enumerate(zip(left, right)):
        timeout, rates, sender = check_settings(a, b)
        first = int(a["first_seed"])
        count = int(a["seeds"])
        cell = calls[index:index + count]
        require(len(cell) == count, "incomplete cell")
        # Identical summaries can carry the same hard failure. Check the verdict
        # before reading station logs, then check the matching calls below.
        durations = [float(call["elapsed_s"]) for call in cell]
        status = audit_status(a, durations)
        statuses.add(status)
        peers = other[index:index + count]
        for seed, (call, peer) in enumerate(zip(cell, peers), first):
            require(int(call["cell"]) == position and int(call["seed"]) == seed and
                    all(call[key] == a[key] for key in ("snr_db", *CELL, "geometry")),
                    "call order, seed or cell mismatch")
            seconds, credit = call_values(call, a)
            call_values(peer, b)
            require(measurements(call) == measurements(peer), "different call results")
            trace_of(call, a)
            name = f"{position}-{seed}.csv"
            check_logs(hold, commands, name, logged, status == "clean")
            if logged:
                events = rows(hold / name)
                check_start(events, call, sender, rates, name)
                check_delivery(events, credit, sender, name)
                check_transfer(events, call, sender, rates, name)
                end = verdict_time(events, rates, sender)
                elapsed_samples = seconds * 48000
                if end is None:
                    require(abs(elapsed_samples - timeout) < 0.5, name + " wrong timeout")
                else:
                    require(abs(elapsed_samples - end) < 0.5, name + " idle time")
        check_totals(a, cell, sum(durations))
        index += count
    require(index == len(calls), "unexpected calls")
    require(len(statuses) == 1, "cannot mix preview and audited runs")
    mode = "on" if logged else "off"
    print(f"{index} matching whole-call reports, {len(left)} cells, audit={statuses.pop()}, logs={mode}")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: check_call_pair.py HOLD_DIRECTORY COMMANDS_DIRECTORY")
    check_pair(Path(sys.argv[1]), Path(sys.argv[2]))
