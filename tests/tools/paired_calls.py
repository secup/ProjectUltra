"""Compare whole calls on matched channel realisations, commands minus hold.

Run paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY
[--decisions | --require-command].
The two builds need the same settings, SNRs and seeds. Their events may diverge.
"""

from array import array
import csv
from functools import lru_cache
from itertools import zip_longest
import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import (airtime, check_cell, check_gain, check_levels, check_requests,
                             climb_supported)
from pooled_ratio import pooled_ratio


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
        check_gain(row, calls.values())
    return cells


def settings_for(left, right):
    # Reports without an explicit gain use the simulator's unity setting.
    if not any("rx_gain_db" in row for arm in (left, right) for _, row, _ in arm.values()):
        return SETTINGS
    for arm in (left, right):
        for _, row, _ in arm.values():
            row["rx_gain_db"] = float(row.get("rx_gain_db", 0))
    return (*SETTINGS, "rx_gain_db")


def check_outcomes(arms):
    # The shorter tables have no station verdicts. If either arm reports
    # them, check both from the logs before crediting bits or airtime.
    if not any("corrupt_files" in row or any("file_verdict" in c for c in calls.values())
               for _, cells in arms for _, row, calls in cells.values()):
        return
    for root, cells in arms:
        for index, row, calls in cells.values():
            require("corrupt_files" in row, "missing file integrity data")
            check_cell(root, index, row, [calls[k] for k in sorted(calls)])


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


def pooled_delta(left, right):
    # Resample the two sums in each ratio with the very same seed indices.
    # A slow failed call changes the denominator even when its rate is zero.
    def totals(calls):
        return ([8 * int(c["delivered_bytes"]) for c in calls],
                [float(c["elapsed_s"]) for c in calls])

    def rate(arm, draw):
        bits, elapsed = arm
        return sum(map(bits.__getitem__, draw)) / sum(map(elapsed.__getitem__, draw))

    a, b = totals(left), totals(right)
    n = len(left)
    delta = rate(b, range(n)) - rate(a, range(n))
    bounds = interval(rate(b, draw) - rate(a, draw) for draw in indices(n))
    return delta, *bounds


DATA = ("data_sent", "member")
RESPONSE = ("settled", "covered", "ack_sent", "ack_disposition", "acknowledged", "recut")
DETAIL = ("snr_db", "seed", "change", "arm", "log", "turn", "rx_burst", "chirp_at",
          "sent_rung", "sent_epoch", "read_rung", "descriptor_rung", "ack_sent_rung",
          "ack_sent_mask", "ack_heard_rung", "ack_heard_mask", "disposition", "requested",
          "accepted", "after_rung", "after_epoch", "covered_ranges", "acknowledged_ranges",
          "delivered_bytes", "elapsed_s")


def read_turns(path, delivered, plan=None):
    # Only the harness's within-call pairing relates B's report to a DATA turn.
    # A detection without such a turn must never shift the rest of the call.
    turns = {}
    events = list(rows(path))
    repeats = check_requests(events, plan, path.name) if plan else set()
    for row in events:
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
        if "ack_sent" in group:
            sent = group["ack_sent"][0]
            if (sent["call"], sent["rx_burst"]) in repeats:
                group["repeat"] = True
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


def supported_move(before, closed, target, repeated):
    # A proven repeat must still be one step from the sender's actual rung.
    source = int(before["rung"])
    if not (4 <= source <= 13 and 4 <= target <= 13):
        return False
    if target < source:
        return True
    if repeated:
        return target == source + 1
    return (closed["rung"] == before["rung"] and closed["epoch"] == before["epoch"]
            and climb_supported(closed, target))


def applied_command(turn, following):
    # A sender can step down on its own. Require B's actual ACK, its application
    # at A and the next DATA key-down, all for the same requested rung.
    if not all(k in turn for k in ("ack_sent", "recut", "settled")):
        return False
    sent = turn["ack_sent"][0]
    heard = turn["ack_disposition"][0]
    move = turn["recut"][0]
    before = turn["data_sent"][0]
    closed = turn["settled"][0]
    target = sent["ack_rung"]
    word = ("ack_type", "ack_group", "ack_mask", "ack_rung", "ack_drive", "ack_epoch")
    # Compare only times and call IDs from the same station. A's recut
    # happens at the disposition, before the new burst starts on the air.
    return (closed["station"] == sent["station"] == "B" and
            closed["call"] == sent["call"] and sent["call"] not in ("", "0") and
            int(closed["sample"]) < int(sent["sample"]) and sent["ack_type"] == "ack" and
            all(sent[k] and sent[k] == heard[k] for k in word) and
            all(e["station"] == "A" for e in (before, heard, move, following)) and
            heard["disposition"] == "applied" and move["accepted"] == "1" and
            before["call"] not in ("", "0") and
            all(e["call"] == before["call"] for e in (heard, move, following)) and
            int(before["sample"]) < int(heard["sample"]) == int(move["sample"])
            <= int(following["chirp_at"]) < int(following["sample"]) and
            int(following["turn"]) == int(before["turn"]) + 1 and
            supported_move(before, closed, int(target), "repeat" in turn) and
            target == move["requested"] == move["rung"] == following["rung"] and
            # M5 OFDM rungs have distinct capacities. With more DATA to
            # send, ARQ re-cuts at the next two-bit epoch.
            move["epoch"] == following["epoch"] == str((int(before["epoch"]) + 1) % 4))


def commanded_split(hold, commands):
    # Once DATA differs, the two receivers need not observe the same fade.
    previous = None
    for a, b in zip_longest(hold, commands):
        if b is None:
            return False  # No transmission to prove the command took effect.
        if a is None or any(evidence(a, kind) != evidence(b, kind) for kind in DATA):
            following = b["data_sent"][0]
            different = a is None or following["rung"] != a["data_sent"][0]["rung"]
            return previous is not None and different and applied_command(previous, following)
        previous = b
    return False


def decisions(snr, seed, arms, streams):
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


def compare(hold, commands, diagnostic, require_command):
    left = load(hold, "hold")
    right = load(commands, "commands")
    require(left.keys() == right.keys(), "different SNRs")
    check_outcomes(((hold, left), (commands, right)))
    settings = settings_for(left, right)
    pairs, summaries, changes = [], [], []
    moved = False
    for snr, (i, a, calls_a) in left.items():
        j, b, calls_b = right[snr]
        if require_command:
            require(a["policy"] == "no_receiver_commands" and
                    b["policy"] == "ofdm_rate_commands", "wrong controller policies")
        for key in settings:
            require(a[key] == b[key], f"different {key} at {snr} dB")
        require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
        check_levels(hold, commands, a, b)
        rates, elapsed = [], []
        seeds = sorted(calls_a)
        for seed in seeds:
            rate_a, time_a, size_a = outcome(calls_a[seed])
            rate_b, time_b, size_b = outcome(calls_b[seed])
            if diagnostic:
                require(a["trace"] == "call_trace", "decisions require call traces")
                arms = (("hold", hold / f"{i}-{seed}.csv", size_a, time_a),
                        ("commands", commands / f"{j}-{seed}.csv", size_b, time_b))
                # A live proof needs the receiver's repeat history for both log formats.
                streams = [read_turns(path, size, row if require_command else None)
                           for (_, path, size, _), row in zip(arms, (a, b))]
                if require_command:
                    moved = moved or commanded_split(*streams)
                changes.extend(decisions(snr, seed, arms, streams))
            rates.append(rate_b - rate_a)
            elapsed.append(time_b - time_a)
            pairs.append((snr, seed, rates[-1], elapsed[-1]))
        hold_calls = [calls_a[k] for k in seeds]
        command_calls = [calls_b[k] for k in seeds]
        summaries.append((snr, *(a[k] for k in settings), a["policy"], b["policy"],
                          *estimate(rates), *estimate(elapsed),
                          *airtime(hold_calls), *airtime(command_calls),
                          *pooled_delta(hold_calls, command_calls),
                          *pooled_ratio(hold_calls, command_calls, indices(len(seeds)))))
    require(not require_command or moved, "no applied command changed a DATA transmission")
    return pairs, summaries, changes, settings


def write(path, fields, data):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def report(hold, commands, out, diagnostic, require_command):
    pairs, summaries, changes, settings = compare(hold, commands, diagnostic, require_command)
    out.mkdir()
    write(out / "pairs.csv", ("snr_db", "seed", "delta_bps", "delta_elapsed_s"), pairs)
    if diagnostic:
        write(out / "decisions.csv", DETAIL, changes)
    write(out / "summary.csv",
          ("snr_db", *settings, "hold_policy", "commands_policy", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s", "hold_pooled_bps", "hold_failures", "hold_failed_s",
           "commands_pooled_bps", "commands_failures", "commands_failed_s",
           "pooled_delta_bps", "pooled_low95", "pooled_high95", "pooled_ratio",
           "ratio_low95", "ratio_high95", "ratio_method", "ratio_draws", "ratio_undefined"),
          summaries)


if __name__ == "__main__":
    if len(sys.argv) < 4 or sys.argv[4:] not in ([], ["--decisions"], ["--require-command"]):
        sys.exit("usage: paired_calls.py HOLD_DIR COMMANDS_DIR NEW_DIR "
                 "[--decisions | --require-command]")
    try:
        report(*(Path(arg) for arg in sys.argv[1:4]), diagnostic=len(sys.argv) == 5,
               require_command=sys.argv[4:] == ["--require-command"])
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"paired_calls: {error}")
