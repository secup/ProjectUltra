"""Verify a whole-call A/A pair with identical radio settings on the simulator's air clock.

Recompute connection and end times, including timeouts, independently of the tool's timer.
"""

from collections import Counter
import csv
import math
from pathlib import Path
import re
import sys


FILE_HEADER_BYTES = 8
UNSEEN = re.compile(b"\x00+")


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def call_times(events, clock_ppm):
    # The relative clock error is shared equally, A slow and B fast for +ppm.
    half_offset = clock_ppm * 0.5e-6
    rates = {"A": 1 - half_offset, "B": 1 + half_offset}
    require(min(rates.values()) > 0, "invalid clock rate")
    connected = None
    sender = None
    receiver = None
    disconnect = None
    for event in events:
        sample = int(event["sample"]) / rates[event["station"]]
        kind = event["event"]
        if event["station"] == "A":
            if kind == "connected" and connected is None:
                connected = sample
            if kind == "call_failed":
                return connected, sample
            if kind in ("file_sent", "transfer_failed"):
                sender = sample
        elif kind == "connected":
            disconnect = None
        elif kind == "disconnected":
            disconnect = sample
        elif kind in ("file_received", "transfer_failed", "file_corrupt"):
            receiver = sample
    if receiver is None:
        receiver = disconnect
    if sender is None or receiver is None:
        return connected, None  # An unfinished call needs the run's timeout.
    return connected, max(sender, receiver)


def check_connect_time(text, samples, name, count=1):
    if samples is None:
        require(text == "", name + " unexpected connect time")
        return
    # Check the sum so averaging can't hide a one-sample error.
    seconds = float(text) if text else 0
    require(seconds > 0 and abs(seconds * 48000 * count - samples) < 0.5,
            name + " wrong connect time")


def check_times(events, call, clock_ppm, timeout, name):
    connected, end = call_times(events, clock_ppm)
    elapsed = float(call["elapsed_s"]) * 48000
    require(elapsed > 0, name + " invalid elapsed time")
    if end is None:
        require(abs(elapsed - timeout) < 0.5, name + " wrong timeout")
    else:
        require(abs(elapsed - end) < 0.5, name + " idle time")
    if "connect_s" in call:
        check_connect_time(call["connect_s"], connected, name)
        if connected is None:
            require(not int(call["delivered_bytes"]), name + " delivery without connection")
        else:
            require(float(call["connect_s"]) <= float(call["elapsed_s"]),
                    name + " connection after call")
    return connected


def file_range(event, size):
    require(event.get("offset") and event.get("length"), "missing stream range")
    offset, length = int(event["offset"]), int(event["length"])
    require(0 <= offset < offset + length <= size + FILE_HEADER_BYTES, "invalid stream range")
    return max(0, offset - FILE_HEADER_BYTES), max(0, offset + length - FILE_HEADER_BYTES)


def interval_total(events, kind, size):
    # Each side sees its own stream in log order. A later retransmission
    # can fill several holes, producing consecutive rows for one event.
    require(0 < size <= (1 << 24) - FILE_HEADER_BYTES, "invalid file size")
    station = {"acknowledged": "A", "covered": "B"}[kind]
    identity = ("station", "event", "sample", "call", "turn", "rx_burst", "offset", "length")
    seen = bytearray(size)
    records = iter(events)
    for event in records:
        if event["event"] != kind:
            continue
        require(event["station"] == station, "wrong station for " + kind)
        begin, end = file_range(event, size)
        part = None
        for gap in UNSEEN.finditer(seen, begin, end):
            if part is None:
                part = event
            else:
                part = next(records, None)
                require(part and all(part.get(k) == event.get(k) for k in identity),
                        "missing or mismatched split file interval")
            require(part.get("file_begin") == str(gap.start()) and
                    part.get("file_end") == str(gap.end()), "wrong " + kind + " file interval")
        if part is None:
            require(event.get("file_begin") == event.get("file_end") == "",
                    "unexpected file interval for header or duplicate")
        else:
            seen[begin:end] = b"\x01" * (end - begin)
    return seen.count(1)


def check_retry_counts(closed, heard):
    # FrameHeard precedes wire parsing. A decoded retry refused there
    # remains an attempt but cannot contribute to the rescued total.
    attempts = sum(e["reread_attempted"] == "1" for e in heard)
    accepted = sum(e["reread_accepted"] == "1" for e in heard)
    decoded, failed = int(closed["decoded"]), int(closed["failed"])
    rescued = int(closed["rescued"])
    refused = sum(e["event"] == "decoded" for e in heard) - decoded
    require(int(closed["reread"]) == attempts, "wrong reread count")
    require(0 <= rescued <= min(accepted, decoded) and
            accepted - rescued <= refused and attempts - rescued <= failed,
            "impossible rescue count")


def check_settlements(events, call):
    # B's two independent reports of the same burst are on the same clock.
    # Some FrameHeard events have no settlement after a disconnect or timeout.
    closed = [e for e in events if e["event"] == "settled"]
    measured = "reread" in call
    verdicts = {}
    members = {}
    for e in events:
        if e["station"] != "B":
            continue
        anchor = e.get("chirp_at")
        if e["event"] in ("descriptor", "descriptor_lost"):
            require(anchor and anchor not in verdicts, "missing or duplicate descriptor anchor")
            verdicts[anchor] = e["event"]
        elif e["event"] in ("decoded", "failed"):
            if measured:
                attempted, accepted = e.get("reread_attempted"), e.get("reread_accepted")
                require(attempted in ("0", "1") and accepted in ("0", "1") and
                        (accepted == "1") == (attempted == "1" and e["event"] == "decoded"),
                        "invalid member reread")
            members.setdefault(anchor, []).append(e)
    for e in closed:
        anchor = e["chirp_at"]
        require(anchor in verdicts, "unmatched descriptor anchor")
        known = verdicts.pop(anchor) == "descriptor"
        require(bool(e["rung"]) == bool(e["epoch"]) == known, "descriptor verdict mismatch")
        heard = members.get(anchor, [])
        require(heard and heard[-1]["sample"] == e["sample"], "settlement without its last member")
        require(len(heard) == int(e["decoded"]) + int(e["failed"]), "wrong member count")
        if measured:
            check_retry_counts(e, heard)
    if measured:
        for key in ("reread", "rescued"):
            require(sum(int(e[key]) for e in closed) == int(call[key]), "wrong call " + key)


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
    heard = {e["sample"] for e in events if e["station"] == "B" and
             e["event"] in ("decoded", "failed", "descriptor", "descriptor_lost")}
    accepted = {(e["turn"], e["sample"]) for e in verdicts if e["station"] == "A"
                and e.get("disposition") in ("applied", "own_rung")}
    for event in events:
        if event["event"] == "acknowledged":
            require((event["turn"], event["sample"]) in accepted,
                    "acknowledged outside its ACK window")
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
    check_settlements(events, call)


def check_file(events, call, size):
    # Coverage alone does not prove that either station reported completion.
    sent = any(e["station"] == "A" and e["event"] == "file_sent" for e in events)
    received = any(e["station"] == "B" and e["event"] == "file_received" for e in events)
    corrupt = any(e["station"] == "B" and e["event"] == "file_corrupt" for e in events)
    failed = any(e["event"] in ("transfer_failed", "call_failed", "file_corrupt") for e in events)
    require(not (received and corrupt), "contradictory receiver verdicts")
    require(not sent or int(call["acknowledged_bytes"]) == size, "incomplete acknowledged file")
    require(not received or int(call["covered_bytes"]) == size, "incomplete received file")
    delivered = size if sent and received and not failed else 0
    require(int(call["delivered_bytes"]) == delivered, "delivery disagrees with station verdicts")
    if "file_verdict" in call:
        verdict = "corrupt" if corrupt else "exact" if received else "none"
        require(call["file_verdict"] == verdict, "wrong file verdict")


def airtime(calls):
    elapsed = sum(float(call["elapsed_s"]) for call in calls)
    require(0 < elapsed < math.inf, "invalid total airtime")
    bits = 8 * sum(int(call["delivered_bytes"]) for call in calls)
    failed = [call for call in calls if int(call["delivered_bytes"]) == 0]
    return bits / elapsed, len(failed), sum(float(call["elapsed_s"]) for call in failed)


def check_totals(row, calls):
    for key in ("reread", "rescued"):
        require(all((key in item) == ("reread" in row) for item in [row, *calls]),
                "incomplete reread report")
        if key in row:
            require(sum(int(call[key]) for call in calls) == int(row[key]), "wrong cell " + key)
    pooled, failures, lost = airtime(calls)
    require(math.isclose(pooled, float(row["pooled_bps"])), "wrong pooled rate")
    require(failures == int(row["failures"]) and math.isclose(lost, float(row["failed_s"])),
            "wrong failure time")
    # Archived A/A reports predate both columns. Never infer zero from their absence.
    require(all(("file_verdict" in call) == ("corrupt_files" in row) for call in calls),
            "incomplete integrity report")
    if "corrupt_files" in row:
        corrupt = sum(call["file_verdict"] == "corrupt" for call in calls)
        require(corrupt == int(row["corrupt_files"]), "wrong corrupt file count")


def climb_supported(closed, target):
    return (target == int(closed["rung"]) + 1 and
            closed["read_rung"] == closed["rung"] and int(closed["decoded"]) > 0)


def check_requests(events, plan, name):
    # Check B's requests even on ACKs A never heard. Return proven repeats.
    if plan["policy"] == "no_receiver_commands":
        require(all(e["ack_rung"] == "0" for e in events if e["event"] == "ack_sent"),
                name + " command in hold arm")
        return set()
    pending, settled, previous, repeats = {}, {}, {}, set()
    for event in events:
        call, burst = event.get("call"), event.get("rx_burst")
        if event["event"] == "settled" and event["station"] == "B":
            before = settled.setdefault(call, int(plan["initial_rung"]))
            if event["rung"] or int(event["decoded"]) > 0:
                settled[call] = int(event["rung"] or event["read_rung"])
            if event["rung"] or settled[call] != before:
                previous.pop(call, None)
            pending[call, burst] = event, settled[call]
        if event["event"] != "ack_sent":
            continue
        last = previous.pop(call, None)
        if event["ack_rung"] == "0" or event["ack_type"] == "close":
            continue
        previous[call] = event["ack_rung"]
        closed, source = pending.pop((call, burst), (None, None))
        where = f"{name} B burst {burst}"
        require(call and burst and closed and event["station"] == "B" and
                int(closed["sample"]) < int(event["sample"]),
                where + " unmatched receiver command")
        target = int(event["ack_rung"])
        require(4 <= target <= 13, where + " invalid OFDM request")
        if target <= source:
            continue
        if closed["rung"]:
            require(climb_supported(closed, target), where + " unsupported climb")
        else:
            require(target == source + 1 and last == event["ack_rung"],
                    where + " climb after lost descriptor")
            repeats.add((call, burst))
    return repeats


def check_cell(root, position, row, calls, repeat=None):
    """Verify a cell and report any retry, even in an unfinished burst."""
    require({"geometry", "peak", "dial_hz", "clock_ppm", "keying", "timeout_samples"}
            <= row.keys(), "missing radio settings, rerun both arms")
    require(row["geometry"] == "wide" and row["trace"] == "call_trace" and
            row["keying"] in ("ptt", "vox") and 0 < float(row["peak"]) < math.inf and
            math.isfinite(float(row["dial_hz"])), "unknown radio settings")
    timeout = int(row["timeout_samples"])
    clock_ppm = float(row["clock_ppm"])
    require(timeout > 0 and math.isfinite(clock_ppm), "invalid clocks")
    size = int(row["file_bytes"])
    require(size > 0 and len(calls) == int(row["seeds"]) >= 5, "incomplete cell")
    require(all(("connect_s" in call) == ("connect_s" in row) for call in calls),
            "incomplete connect time report")
    connections = []
    attempted = False
    for seed, call in enumerate(calls, int(row["first_seed"])):
        require(int(call["cell"]) == position and int(call["seed"]) == seed and
                call["snr_db"] == row["snr_db"], "call order or seed mismatch")
        name = f"{position}-{seed}.csv"
        if repeat is not None:
            require((root / name).read_bytes() == (repeat / name).read_bytes(), name)
        events = rows(root / name)
        attempted |= any(e.get("reread_attempted") == "1" for e in events)
        check_requests(events, row, name)
        check_trace(events, call, size)
        first = next((e["rung"] for e in events if e["event"] == "data_sent"), None)
        require(first is None or first == row["initial_rung"], name + " wrong starting rung")
        require(first is not None or not int(call["delivered_bytes"]), name + " delivery without DATA")
        check_file(events, call, size)
        connected = check_times(events, call, clock_ppm, timeout, name)
        if connected is not None:
            connections.append(connected)
    if "connect_s" in row:
        total = math.fsum(connections) if connections else None
        check_connect_time(row["connect_s"], total, "summary", len(connections))
    check_totals(row, calls)
    return attempted


def check_gain(row, calls):
    measured = "rx_gain_db" in row
    require(math.isfinite(float(row.get("rx_gain_db", 0))), "invalid rx_gain_db")
    for call in calls:
        for name in ("a_clipped_samples", "b_clipped_samples"):
            require((name in call) == measured, "incomplete clipped sample counts")
            if measured:
                text = call[name]
                require(text and text.isascii() and text.isdecimal() and
                        int(text) <= int(row["timeout_samples"]), "invalid clipped sample count")


def check_levels(left, right, row, other):
    # Equal seeds alone don't prove that the same slow drift was applied.
    profile = row["channel"].partition("/")[2]
    if not profile:
        return
    require(row.get("snr_reference") == other.get("snr_reference") == "pep_over_noise_3khz",
            "wrong SNR reference")
    random = profile.startswith("qsb-")
    require(random or profile == "levels", "unknown level profile")
    duration = int(row["timeout_samples"]) / 48000
    first = int(row["first_seed"])
    for seed in range(first, first + int(row["seeds"])):
        name = f"levels-{seed}.csv"
        require((left / name).read_bytes() == (right / name).read_bytes(),
                "different levels in " + name)
        points = rows(left / name)
        require(len(points) >= 2 and float(points[0]["time_s"]) == 0, "missing level origin")
        previous = -1
        for index, point in enumerate(points):
            t, db = float(point["time_s"]), float(point["level_db"])
            require(previous < t < math.inf and math.isfinite(db), "invalid level trace")
            if random:
                require(t == index, "missing one-second knot")
            previous = t
        require(previous >= duration, "levels end before timeout")


def check_pair(hold, repeat):
    left = rows(hold / "summary.csv")
    right = rows(repeat / "summary.csv")
    require(len(left) == len(right) > 0, "missing rows")
    require((hold / "calls.csv").read_bytes() == (repeat / "calls.csv").read_bytes(),
            "different call results")
    calls = rows(hold / "calls.csv")
    index = 0
    for position, (a, b) in enumerate(zip(left, right)):
        # Older A/A reports used the commands label with both controllers off.
        require(a.pop("arm") == "hold" and b.pop("arm") in ("hold", "commands"), "wrong arms")
        require(a == b and a["policy"] == "no_receiver_commands", "different summaries")
        check_levels(hold, repeat, a, b)
        count = int(a["seeds"])
        group = calls[index:index + count]
        check_gain(a, group)
        check_cell(hold, position, a, group, repeat)
        index += count
    require(index == len(calls), "unexpected calls")
    print(f"{index} matching whole calls, {len(left)} cells")


if __name__ == "__main__":
    if len(sys.argv) != 3:
        sys.exit("usage: check_call_pair.py HOLD_DIRECTORY REPEAT_DIRECTORY")
    check_pair(Path(sys.argv[1]), Path(sys.argv[2]))
