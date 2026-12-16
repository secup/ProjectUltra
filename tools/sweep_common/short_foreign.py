#!/usr/bin/env python3
"""Question 1. Audit the complete station trials before reporting unsolicited replies."""
import argparse
import csv
import math
import re
import sys
from collections import Counter, defaultdict, namedtuple

HEADER = ("run_id,cell,seed,kind,type,channel,snr_db,mode,station_hash,deaf_class,answer_bits,"
          "wanted_snr_db,foreign_tx,chirps,candidates,decode_reads,decode_rereads,wrong_accepts,"
          "keyed,raw_keyed,wanted_missed,noise_s,min_margin,signature_readings").split(",")
SIDE = "run_id,cell,seed,index,role,margin".split(",")
Trial = namedtuple("Trial", HEADER)
Reading = namedtuple("Reading", SIDE)
BLOCKS = {
    "mixture": (1_000_000, 30_000), "opposite": (1_030_000, 5000),
    "one_bit": (1_035_000, 5000), "classes": (1_040_000, 5000),
    "near_far": (1_045_000, 5000), "two_callers": (1_050_000, 2500),
    "legacy": (1_055_000, 5000), "noise": (1_060_000, 96),
}
CHANNELS = ("awgn", "good", "moderate", "poor")
TYPES = ("call", "answer", "data1", "data2", "data3", "connect", "connect_ack",
         "disconnect", "ident")
COUNTS = HEADER[12:19]
# wire::hashCallsign for the fixed listener W1AW and its silent peer VE2ABC.
TARGETS = {"idle": 0xEFFAA8, "window": 0xB4DC2C}


def number(field):
    if not re.fullmatch(r"0|[1-9][0-9]*", field):
        raise ValueError(f"invalid count {field!r}")
    return int(field)


def margin(field):
    if not field:
        return None
    if not re.fullmatch(r"-?[0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?", field):
        raise ValueError("invalid margin")
    value = float(field)
    if not math.isfinite(value):
        raise ValueError("non-finite margin")
    return value


def records(paths, header, row_type):
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.reader(file, strict=True)
            try:
                if next(reader, None) != header:
                    raise ValueError("wrong header")
                for fields in reader:
                    if len(fields) != len(header):
                        raise ValueError("wrong field count")
                    yield row_type(*fields)
            except (csv.Error, ValueError) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error


def check_address(row, seed):
    role = "call" if row.mode == "idle" else "answer"
    if row.type in ("call", "answer"):
        if (not re.fullmatch(r"[0-9A-F]{6}", row.station_hash)
                or number(row.deaf_class) > 15
                or row.answer_bits not in (("224", "336") if row.type == "answer" else ("",))):
            raise ValueError("invalid signature fields")
        station = int(row.station_hash, 16)
        if (row.kind not in ("opposite", "one_bit")
                and station in (*TARGETS.values(), 0, 0xFFFFFF)):
            raise ValueError("expected a foreign station")
    elif any((row.station_hash, row.deaf_class, row.answer_bits)):
        raise ValueError("unexpected signature fields")
    if row.kind == "opposite":
        other = "answer" if role == "call" else "call"
        if (row.type, row.station_hash, row.deaf_class) != (other, "ABCDEF", "3"):
            raise ValueError("wrong opposite role")
    if row.kind == "one_bit":
        expected = TARGETS[row.mode] ^ (1 << ((seed // 2) % 24))
        if row.type != role or row.station_hash != f"{expected:06X}":
            raise ValueError("wrong bit or role")
    if row.kind == "classes":
        bits = ("", "224", "336")[seed % 3]
        if (row.type != role or row.answer_bits != bits
                or row.deaf_class != str((seed // 3) % 16)):
            raise ValueError("wrong class case")


def check_trial(row, seed):
    if not row.run_id or not re.fullmatch(r"[A-Za-z0-9_-]+", row.cell):
        raise ValueError("missing run or invalid cell")
    if row.kind == "near_far":
        if (row.snr_db != "20" or row.wanted_missed not in ("0", "1")
                or row.wanted_snr_db not in {str(i) for i in range(-10, 11, 2)}):
            raise ValueError("missing near/far outcome or invalid level")
        invited = number(row.raw_keyed) - number(row.keyed)
        if invited < 0 or invited > int(row.wanted_missed == "0"):
            raise ValueError("inconsistent near/far transmission count")
    elif row.wanted_snr_db or row.wanted_missed or row.raw_keyed:
        raise ValueError("unexpected wanted signal")
    if row.kind == "noise":
        block = (seed - BLOCKS["noise"][0]) // 24
        if ((row.type, row.channel, row.mode, row.foreign_tx, row.noise_s)
                != ("noise", CHANNELS[block], "idle", "0", "3600")
                or any((row.snr_db, row.station_hash, row.deaf_class, row.answer_bits))):
            raise ValueError("wrong noise exposure")
        return
    if (row.type not in TYPES or row.channel not in CHANNELS or row.mode not in TARGETS
            or row.noise_s or row.snr_db not in {str(i) for i in range(-10, 21, 2)}):
        raise ValueError("invalid signal")
    if row.kind in ("legacy", "one_bit", "opposite") and row.mode != ("idle", "window")[seed % 2]:
        raise ValueError("wrong listening mode")
    if row.kind == "legacy" and row.type != "connect":
        raise ValueError("legacy requires a full call")
    if row.kind == "two_callers":
        if (row.type, row.mode, row.foreign_tx) != ("call", "idle", "2"):
            raise ValueError("expected a pair of calls")
    elif row.foreign_tx != "1":
        raise ValueError("expected one transmission")
    check_address(row, seed)


def check_readings(paths, noise, totals):
    readings = defaultdict(dict)
    for row in records(paths, SIDE, Reading):
        seed = number(row.seed)
        hour = noise.get(seed)
        if not hour or (row.run_id, row.cell) != (hour.run_id, hour.cell):
            raise ValueError(f"unmatched noise reading for seed {seed}")
        index = number(row.index)
        if index in readings[seed] or row.role not in ("call", "answer"):
            raise ValueError(f"duplicate or invalid reading for seed {seed}")
        readings[seed][index] = margin(row.margin)
    for seed, hour in noise.items():
        values = readings[seed]
        if len(values) != number(hour.signature_readings):
            raise ValueError(f"missing or extra signature readings for seed {seed}")
        if values and max(values) != len(values) - 1:
            raise ValueError(f"gap in readings for seed {seed}")
        scores = [score for score in values.values() if score is not None]
        if min(scores, default=None) != margin(hour.min_margin):
            raise ValueError(f"noise minimum does not match readings for seed {seed}")
        totals["noise", hour.channel].update(readings=len(values), scored=len(scores))


def read(paths, sides):
    pending = {s: kind for kind, (start, count) in BLOCKS.items()
               for s in range(start, start + count)}
    totals = defaultdict(Counter)
    noise = {}
    incidents = []
    for row in records(paths, HEADER, Trial):
        seed = number(row.seed)
        if pending.pop(seed, None) != row.kind:
            raise ValueError(f"duplicate, unplanned or wrong block for seed {seed}")
        try:
            check_trial(row, seed)
            minimum = margin(row.min_margin)
            if not number(row.signature_readings) and minimum is not None:
                raise ValueError("margin without a reading")
            counts = {key: number(getattr(row, key)) for key in COUNTS}
        except ValueError as error:
            raise ValueError(f"seed {seed}: {error}") from error
        counts.update(trials=1, missed=int(row.wanted_missed or "0"))
        if row.kind == "noise":
            noise[seed] = row
        elif row.kind == "near_far":
            counts["raw_keyed"] = number(row.raw_keyed)
            totals[int(row.wanted_snr_db)].update(counts)
        if row.kind in ("mixture", "noise"):
            totals[row.kind, row.channel].update(counts)
        totals[row.kind].update(counts)
        if counts["wrong_accepts"] or counts["keyed"]:
            incidents.append((seed, row.kind, row.min_margin))
    if pending:
        raise ValueError(f"missing seed {min(pending)} ({len(pending)} absent)")
    check_readings(sides, noise, totals)
    return totals, sorted(incidents)


def summary(label, counts):
    # The rule of three applies to independent opportunities. A simultaneous pair
    # shares a draw. Only uninvited key-downs enter the table.
    trials = counts["trials"]
    events = counts["keyed"]
    upper = f"{3 / trials:.8g}" if trials and not events else "-"
    return " ".join(map(str, ("Q1", label, trials, *(counts[k] for k in COUNTS), upper)))


def report(paths, sides):
    totals, incidents = read(paths, sides)
    lines = ["Q1 unused 1052500-1054999",
             "Q1 group trials " + " ".join(COUNTS) + " zero_event_bound_per_trial"]
    lines.append(summary("mixture", totals["mixture"]))
    for channel in CHANNELS:
        lines.append(summary("mixture_" + channel, totals["mixture", channel]))
    for kind in BLOCKS:
        if kind not in ("mixture", "noise"):
            lines.append(summary(kind, totals[kind]))
    lines.append("Q1 wanted_snr_db wanted_trials wanted_missed raw_keyed")
    for db in range(-10, 11, 2):
        level = totals[db]
        lines.append(f'Q1 {db} {level["trials"]} {level["missed"]} {level["raw_keyed"]}')
    lines.append("Q1 Noise labels allocate hours. Fading has no effect without a signal.")
    lines.append("Q1 channel hours chirps candidates reads rereads accepts keyed "
                 "zero_accept_bound_per_hour readings scored")
    for channel in CHANNELS:
        counts = totals["noise", channel]
        bound = "-" if counts["wrong_accepts"] else 3 / counts["trials"]
        fields = [counts[k] for k in COUNTS[1:]]
        lines.append(" ".join(map(str, ("Q1", channel, counts["trials"], *fields, bound,
                                        counts["readings"], counts["scored"]))))
    for seed, kind, minimum in incidents:
        lines.append(f"Q1 inspect {kind} seed={seed} min_margin={minimum or '-'}")
    if totals["mixture"]["keyed"] or totals["noise"]["wrong_accepts"]:
        lines.append("Q1 FAIL")
    elif any(kind != "mixture" for _, kind, _ in incidents):
        lines.append("Q1 INVESTIGATE")
    else:
        lines.append("Q1 PASS")
    return lines


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--outcomes", required=True, nargs="+", action="extend")
    parser.add_argument("--margins", required=True, nargs="+", action="extend")
    args = parser.parse_args()
    try:
        lines = report(args.outcomes, args.margins)
    except (OSError, ValueError) as error:
        print(f"short_foreign: {error}", file=sys.stderr)
        return 1
    print(*lines, sep="\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
