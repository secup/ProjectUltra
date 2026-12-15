"""Compare whole calls on matched channel realisations, commands minus hold.

Run paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY [--decisions].
The two builds need the same settings, SNRs and seeds. Their events may diverge.
"""

from array import array
import csv
from functools import lru_cache
from itertools import zip_longest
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
        require(math.isfinite(8 * size / seconds), "invalid rate")
        calls[seed] = call
    for _, row, calls in cells.values():
        require(len(calls) == int(row["seeds"]), "missing seed")
    return cells


def outcome(call):
    seconds, size = float(call["elapsed_s"]), int(call["delivered_bytes"])
    return 8 * size / seconds, seconds, size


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


def interval(samples):
    draws = sorted(samples)
    # Nearest ranks for the central 95%, as in the per-arm reports.
    return draws[DRAWS // 40 - 1], draws[DRAWS - DRAWS // 40 - 1]


def estimate(values):
    n = len(values)
    bounds = interval(sum(map(values.__getitem__, draw)) / n for draw in indices(n))
    return sum(values) / n, *bounds


DATA = ("data_sent", "member")
RESPONSE = ("settled", "covered", "ack_sent", "ack_disposition", "acknowledged", "recut")
DETAIL = ("snr_db", "seed", "change", "arm", "log", "turn", "rx_burst", "chirp_at",
          "sent_rung", "sent_epoch", "read_rung", "descriptor_rung", "ack_sent_rung",
          "ack_sent_mask", "ack_heard_rung", "ack_heard_mask", "disposition", "requested",
          "accepted", "after_rung", "after_epoch", "covered_ranges", "acknowledged_ranges",
          "delivered_bytes", "elapsed_s")


def read_turns(path, delivered):
    # Only the harness's within-call pairing relates B's report to a DATA turn.
    # A detection without such a turn must never shift the rest of the call.
    turns = {}
    for row in rows(path):
        turn, kind = row["turn"], row["event"]
        if not turn:
            require(kind not in DATA + ("ack_disposition", "recut", "acknowledged"),
                    f"missing sender turn in {path}")
            continue
        if kind == "data_sent":
            require(turn not in turns and row["chirp_at"], f"invalid DATA in {path}")
            turns[turn] = {}
        require(kind in DATA + RESPONSE and turn in turns, f"unknown turn in {path}")
        group = turns[turn]
        require(kind in ("member", "covered", "acknowledged") or kind not in group,
                f"duplicate {kind} in {path}")
        group.setdefault(kind, []).append(row)
    require(turns or not delivered, f"delivery without DATA in {path}")
    for group in turns.values():
        key = group["data_sent"][0]
        require(group.get("ack_disposition") and group["ack_disposition"][0]["disposition"] and
                len(group.get("member", [])) == int(key["slots"]) > 0,
                f"incomplete turn in {path}")
        require(bool(key["rx_burst"]) == ("settled" in group) and
                all(row["rx_burst"] == key["rx_burst"] for block in group.values()
                    for row in block), f"inconsistent receiver in {path}")
    return list(turns.values())


def evidence(turn, kind):
    # The two runs may assign different local counters to the same observations.
    return [{k: v for k, v in row.items() if k not in ("call", "turn", "rx_burst")}
            for row in turn.get(kind, [])]


def details(turn):
    def first(kind):
        return turn.get(kind, [{}])[0]

    def intervals(kind):
        return " ".join(f"[{e['file_begin']},{e['file_end']})"
                        for e in turn.get(kind, []) if e["file_begin"])

    key, closed = first("data_sent"), first("settled")
    sent, heard, move = first("ack_sent"), first("ack_disposition"), first("recut")
    return (key.get("turn"), key.get("rx_burst"), key.get("chirp_at"),
            key.get("rung"), key.get("epoch"), closed.get("read_rung"), closed.get("rung"),
            sent.get("ack_rung"), sent.get("ack_mask"), heard.get("ack_rung"),
            heard.get("ack_mask"), heard.get("disposition"), move.get("requested"),
            move.get("accepted"), move.get("rung"), move.get("epoch"),
            intervals("covered"), intervals("acknowledged"))


def decisions(snr, seed, arms):
    streams = [read_turns(path, size) for _, path, size, _ in arms]
    changed = False
    for left, right in zip_longest(*streams, fillvalue={}):
        # Stop at the first different transmission, including timing, slot
        # contents or one side stopping. Later fades need not correspond.
        split = [k for k in DATA if evidence(left, k) != evidence(right, k)]
        delta = split or [k for k in RESPONSE if evidence(left, k) != evidence(right, k)]
        if not delta:
            continue
        changed = True
        for (arm, path, size, duration), turn in zip(arms, (left, right)):
            yield (snr, seed, " ".join(delta), arm, path.name, *details(turn), size, duration)
        if split:
            return
    # The handshake or terminal verdict can differ without any DATA decision.
    if not changed and arms[0][2:] != arms[1][2:]:
        for arm, path, size, duration in arms:
            yield (snr, seed, "outcome_only", arm, path.name, *details({}), size, duration)


def compare(hold, commands, diagnostic):
    left = load(hold, "hold")
    right = load(commands, "commands")
    require(left.keys() == right.keys(), "different SNRs")
    pairs, summaries, changes = [], [], []
    for snr, (i, a, calls_a) in left.items():
        j, b, calls_b = right[snr]
        for key in SETTINGS:
            require(a[key] == b[key], f"different {key} at {snr} dB")
        require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
        rates, elapsed = [], []
        for seed in sorted(calls_a):
            rate_a, time_a, size_a = outcome(calls_a[seed])
            rate_b, time_b, size_b = outcome(calls_b[seed])
            if diagnostic:
                require(a["trace"] == "call_trace", "decisions require call traces")
                arms = (("hold", hold / f"{i}-{seed}.csv", size_a, time_a),
                        ("commands", commands / f"{j}-{seed}.csv", size_b, time_b))
                changes.extend(decisions(snr, seed, arms))
            rates.append(rate_b - rate_a)
            elapsed.append(time_b - time_a)
            pairs.append((snr, seed, rates[-1], elapsed[-1]))
        summaries.append((snr, *(a[k] for k in SETTINGS), a["policy"], b["policy"],
                          *estimate(rates), *estimate(elapsed)))
    return pairs, summaries, changes


def write(path, fields, data):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def report(hold, commands, out, diagnostic):
    pairs, summaries, changes = compare(hold, commands, diagnostic)
    out.mkdir()
    write(out / "pairs.csv", ("snr_db", "seed", "delta_bps", "delta_elapsed_s"), pairs)
    if diagnostic:
        write(out / "decisions.csv", DETAIL, changes)
    write(out / "summary.csv",
          ("snr_db", *SETTINGS, "hold_policy", "commands_policy", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s"), summaries)


if __name__ == "__main__":
    if len(sys.argv) < 4 or sys.argv[4:] not in ([], ["--decisions"]):
        sys.exit("usage: paired_calls.py HOLD_DIR COMMANDS_DIR NEW_DIR [--decisions]")
    try:
        report(*(Path(arg) for arg in sys.argv[1:4]), diagnostic=len(sys.argv) == 5)
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"paired_calls: {error}")
