"""Compare a status queued first or last in a single dial.

Run python -I -B compare_batch.py PLAN.csv RESULTS NEW.csv. Plan bytes name
the file or log only. For each planned pair, credit an item once both ends
report it by the limit. Charged seconds count the deadline on a miss, even
an early failure. Deltas are first minus last, so negative means faster
status-first. Gains are deliveries only status-first achieved.

Goodput counts credited application bytes, including partial batches, over
all elapsed call time. The opening raw rates describe only the first DATA
turns. Later adaptive rungs are absent from this evidence.
"""

import csv
from dataclasses import dataclass
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from compare import CELL, change, comparison
from evidence import AIR, CAPACITY, FALLBACKS, HZ, MODES, PREFIXED, RUNGS, regular, require

CALL = """seed band fading snr_db dial_hz if_filter costs limit setup fallback picked_rung first_sent_rung
bursts members elapsed timeout delivered""".split()
HEADER = CALL + "index kind bytes encoded received confirmed".split()
ARMS = ("first", "last")
STATUS = 20  # the fixed status text, sent raw with an eight-byte header
MAX_FILE = (1 << 24) - 28 - (STATUS + 8)  # fit even if both items are raw


@dataclass(frozen=True)
class Call:
    elapsed: int
    timeout: int
    turns: int
    members: int
    sent: int
    encoded: tuple  # status, file
    times: tuple  # status, file, batch in samples, None for a miss


def integer(text):
    value = int(text)
    require(str(value) == text, "noncanonical integer")
    return value


def records(folder):
    regular(folder, directory=True)
    require({p.name for p in folder.iterdir()} == {"batch.csv"}, "missing or extra evidence")
    path = folder / "batch.csv"
    regular(path)
    with path.open(encoding="utf-8", newline="") as source:
        header, a, b = csv.reader(source, strict=True)
    require(header == HEADER and len(a) == len(b) == len(header), "batch schema")
    require(a[:len(CALL)] == b[:len(CALL)], "conflicting call records")
    text = {"band", "fading", "snr_db", "dial_hz", "if_filter", "costs", "setup", "kind"}
    return [{key: value if key in text else integer(value) for key, value in zip(header, row)}
            for row in (a, b)]


def check_call(row, case):
    require((row["seed"], row["band"], row["fading"], float(row["snr_db"]), float(row["dial_hz"]),
             row["if_filter"], row["costs"], row["limit"]) ==
            (case.seed, case.band, case.fading, case.snr_db, case.dial_hz, case.if_filter, case.costs,
             case.limit),
            "call differs from plan")
    mode, fallback = row["setup"], row["fallback"]
    require(mode in MODES and fallback in (0, 1), "setup")
    picked, sent = row["picked_rung"], row["first_sent_rung"]
    if mode == "none":
        # A fallback attempt or a first burst can end without a connection.
        require(picked == 0, "rung without setup")
    else:
        require(picked in RUNGS and case.air.members[picked - 1] and
                fallback == int(mode in FALLBACKS), "setup conflict")
    turns, members, elapsed = row["bursts"], row["members"], row["elapsed"]
    require(0 < elapsed <= case.limit, "elapsed")
    require(sent in (0,) + RUNGS and bool(sent) == bool(turns) and
            (not sent or case.air.members[sent - 1]), "first DATA rung")
    # The opening burst is at its own rung, a later one at any.
    most = case.air.members[sent - 1] + (turns - 1) * max(case.air.members) if sent else 0
    require(0 <= turns <= members <= min(most, elapsed), "invalid DATA counts")
    require(row["timeout"] in (0, 1) and (not row["timeout"] or elapsed == case.limit),
            "timeout")


def stamps(rows, field, limit):
    elapsed = rows[0]["elapsed"]
    a, b = (row[field] for row in rows)
    for stamp in (a, b):
        require(stamp == -1 or 0 < stamp <= elapsed or limit < stamp < 2**63, field)
    require(b == -1 or 0 < a <= b, f"out of order {field}")
    # The last card callback can observe an event beyond the observation limit.
    return [stamp if 0 < stamp <= limit else None for stamp in (a, b)]


def check_stream(rows, received, case):
    row = rows[0]
    prefix = 18 if row["setup"] in PREFIXED else 0
    require(prefix + sum(r["encoded"] for r in rows) <= 2**24, "batch too large")
    if not any(received):
        return
    # Aggregate counts name only the opening rung. It sent at least the members
    # the later bursts cannot hold. Give the others the largest capacity.
    sent = row["first_sent_rung"]
    require(sent, "receipt without completed DATA")
    needed = prefix + sum(r["encoded"] for r, at in zip(rows, received) if at)
    later = (row["bursts"] - 1) * max(case.air.members)
    opening = max(1, row["members"] - later)
    capacity = opening * CAPACITY[sent - 1]
    raw = case.air.raw[sent - 1]
    # Frame 4 answers a caller whose first burst was not read: its members carried nothing.
    missed = row["setup"] == "burst-short"
    require(not missed or row["bursts"] > 1, "receipt from a missed first burst")
    require(needed <= (0 if missed else capacity) + (row["members"] - opening) * max(CAPACITY),
            "receipt exceeds DATA capacity")
    rate = 8 * needed * HZ / row["elapsed"]
    require(rate <= case.air.shannon(case.snr_db) and
            rate <= (raw if row["bursts"] == 1 else max(case.air.raw)), "impossible encoded rate")


def read_arm(folder, arm, case):
    rows = records(folder)
    row = rows[0]
    check_call(row, case)
    require([r["index"] for r in rows] == [0, 1], "queue indices")
    status, file = rows if arm == "first" else reversed(rows)
    require((status["kind"], status["bytes"], status["encoded"]) ==
            ("status", STATUS, STATUS + 8), "wrong status")
    require((file["kind"], file["bytes"]) == (case.kind, case.size), "wrong file")
    # sample.bin has a 20-byte metadata item plus the 8-byte content header.
    # A compressed body includes a four-byte original size and must save space.
    body = file["encoded"] - 28
    require(body == case.size or 4 < body < case.size, "wrong file encoding")
    received = stamps(rows, "received", case.limit)
    confirmed = stamps(rows, "confirmed", case.limit)
    # Only an ACK confirms, and the first one connects the caller.
    require(row["setup"] != "none" or not any(confirmed), "confirmation without setup")
    check_stream(rows, received, case)
    times = []
    for receipt, confirmation in zip(received, confirmed):
        require(not confirmation or (receipt and receipt <= confirmation),
                "early or unbacked confirmation")
        times.append(max(receipt, confirmation) if confirmation else None)
    if arm == "last":
        times.reverse()
    batch = max(times) if all(times) else None
    require(row["delivered"] == int(batch is not None), "batch credit")
    require(not batch or (not row["timeout"] and row["elapsed"] == batch), "batch clock")
    return Call(row["elapsed"], row["timeout"], row["bursts"], row["members"],
                row["first_sent_rung"], (status["encoded"], file["encoded"]), (*times, batch))


def pair(root, index, case):
    folder = root / str(index)
    regular(folder, directory=True)
    require({p.name for p in folder.iterdir()} == set(ARMS), f"wrong arms at {index}")
    calls = []
    for arm in ARMS:
        try:
            calls.append(read_arm(folder / arm, arm, case))
        except (ValueError, csv.Error) as error:
            raise ValueError(f"{index}/{arm}: {error}") from error
    require(calls[0].encoded == calls[1].encoded, f"unmatched encodings at {index}")
    return calls


def traffic(row, arm, calls, size, air):
    rungs = sorted({call.sent for call in calls if call.sent})
    row[arm + "_opening_raw_bps"] = " ".join(f"R{r}={air.raw[r - 1]:.12g}" for r in rungs)
    row[arm + "_data_turns"] = sum(c.turns for c in calls)
    row[arm + "_members"] = sum(c.members for c in calls)
    row[arm + "_timeouts"] = sum(c.timeout for c in calls)
    total = sum(c.elapsed for c in calls)
    credited = sum((STATUS if c.times[0] else 0) + (size if c.times[1] else 0) for c in calls)
    row[arm + "_elapsed_s"] = total / HZ
    row[arm + "_delivered_bytes"] = credited
    row[arm + "_bps"] = 8 * credited * HZ / total


def summarize(key, group, root):
    require(key[0] in ("file", "log") and key[1] <= MAX_FILE, "file or log must fit with status")
    pairs = [pair(root, index, case) for index, case in group.values()]
    row = dict(zip(CELL, key))
    air = AIR[row["band"]]
    row.update(pairs=len(group), seeds=" ".join(map(str, group)),
               shannon_bps=air.shannon(row["snr_db"]))
    for arm, calls in zip(ARMS, zip(*pairs)):
        traffic(row, arm, calls, key[1], air)
    limit = key[-1] * HZ
    for i, name in enumerate(("status", "file", "batch")):
        times = [(a.times[i], b.times[i]) for a, b in pairs]
        for arm, stamps_in_arm in zip(ARMS, zip(*times)):
            row[name + "_delivered_" + arm] = sum(t is not None for t in stamps_in_arm)
        for label, sign in (("gain", 1), ("loss", -1)):
            row[f"{name}_{label}_seeds"] = " ".join(str(seed) for seed, (a, b) in zip(group, times)
                                                    if bool(a) - bool(b) == sign)
        # change subtracts its first column from its second.
        change(row, name + "_charged_s", (((b or limit) / HZ, (a or limit) / HZ)
                                          for a, b in times), ("last", "first"))
    return row


def compare(manifest, root, output):
    regular(root, directory=True)
    comparison(manifest, (root,), output, summarize)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: compare_batch.py PLAN.csv RESULTS NEW.csv")
    try:
        compare(*map(Path, sys.argv[1:]))
    except (OSError, ValueError, csv.Error) as error:
        sys.exit(f"batch comparison failed: {error}")
