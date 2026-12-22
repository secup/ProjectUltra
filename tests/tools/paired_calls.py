"""Compare whole calls on matched channel realisations, commands minus hold.

Run paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY.
The two builds need the same settings, cells and seeds. Their events may diverge.
A cell is its A-to-B SNR, direction, B-to-A SNR and level scripts.
"""

from array import array
import csv
from functools import lru_cache
import math
from pathlib import Path
import sys
from typing import NamedTuple, Optional


SETTINGS = ("channel", "geometry", "initial_rung", "file_bytes", "peak", "dial_hz",
            "clock_ppm", "keying", "timeout_samples", "ofdm_window", "first_seed", "seeds", "trace",
            "occupied_hz", "raw_bps", "shannon_bps")
# A cell beyond its A-to-B SNR: who sends, the B-to-A SNR and each way's level script.
CELL = ("direction", "snr_ba_db", "level_ab", "level_ba")
DRAWS = 10000  # Same whole-seed bootstrap as transfer_sweep/accounting.cpp.
CHECKS = ("false_ack", "capacity", "shannon", "both_keyed", "late_key", "tiling")
CATEGORIES = ("listen", "keying", "data_head", "duplicate", "useful", "redundant", "refused",
              "deaf", "lost", "ack", "control", "both_keyed", "turnaround", "dead", "close",
              "late", "open")


def require(ok, message):
    if not ok:
        raise ValueError(message)


def rows(path):
    # One trace holds a knot per second. Long calls exceed csv's default field limit.
    previous = csv.field_size_limit(2**31 - 1)
    try:
        with path.open(encoding="utf-8", newline="") as stream:
            reader = csv.DictReader(stream)
            fields = reader.fieldnames or []
            require(len(fields) == len(set(fields)), f"duplicate column in {path.name}")
            for row in reader:
                require(None not in row and None not in row.values(), f"incomplete {path.name} row")
                yield row
    finally:
        csv.field_size_limit(previous)


def air_samples(seconds):
    # Count starts strictly before the cutoff. Multiplication alone can
    # move an exact boundary past a sample or erase a partial sample.
    whole = int(seconds * 48000)
    return whole + (whole / 48000 < seconds)


def audit_status(row, durations):
    """Verify the cell before scoring it, even if the caller ignored the sweep's exit."""
    if not any(key.startswith("audit_") for key in row):
        return "preview"

    def count(name):
        text = row.get("audit_" + name, "")
        require(text.isascii() and text.isdecimal(), f"missing or invalid audit_{name}")
        return int(text)

    require(count("calls") == int(row["seeds"]), "audit does not cover every seed")
    require(count("invalid") == 0, "invalid air audit")
    for name in CHECKS:
        require(count(name + "_failures") == 0, f"failed air audit: {name}")
    require(count("both_keyed_samples") == 0, "both stations keyed")
    samples = sum(count(name + "_samples") for name in CATEGORIES)
    # Each call owns its final partial sample. Rounding the pooled seconds loses those edges.
    require(samples == sum(map(air_samples, durations)), "wrong audit airtime")
    return "clean"


def cell_of(row):
    # The A-to-B SNR, then CELL's values in order, each SNR as a number.
    snr, snr_ba = float(row["snr_db"]), float(row["snr_ba_db"])
    require(math.isfinite(snr) and math.isfinite(snr_ba), "invalid SNR")
    return snr, row["direction"], snr_ba, row["level_ab"], row["level_ba"]


def trace_of(call, summary):
    trace = call["level_trace"]
    ab, ba = call["level_ab"], call["level_ba"]
    if not any(level.startswith("slow-fade ") for level in (ab, ba)):
        require(trace == "none", "expected level_trace=none without slow fading")
        return trace
    require(ab == ba and trace and trace != "none", "missing or nonreciprocal slow-fade trace")
    points = trace.split()
    timeout = int(summary["timeout_samples"])
    require(len(points) == 1 + (timeout + 47999) // 48000, "wrong slow-fade duration")
    for second, point in enumerate(points):
        time, _, db = point.partition(":")
        require(time == str(second) and math.isfinite(float(db)), "invalid slow-fade knot")
    return trace


def positive(text):
    return text.isascii() and text.isdecimal() and int(text) > 0


def rung_code(text):
    # wire.md: a five-bit code, with zero reserved for no rung.
    return positive(text) and int(text) < 1 << 5


def opened_by_burst(call):
    """Whether DATA went out before the caller connected. Sweeps without the column had none."""
    return call.get("first_burst") == "1"


def declared_start(call, initial):
    seed = call["seed"]
    pick = call.get("picked_rung", "")
    if initial != "auto":
        require(not pick, f"unexpected picked_rung at seed {seed}")
        require(rung_code(initial), f"invalid initial_rung at seed {seed}")
        return int(initial)
    if not call["connect_s"]:
        require(not pick, f"pick without a connection at seed {seed}")
        return None
    require(pick, f"missing picked_rung at seed {seed}")
    require(rung_code(pick), f"invalid picked_rung at seed {seed}")
    return int(pick)


def check_sent_rungs(call, summary, delivered):
    # A blank histogram means no DATA or an unknown rung. A nonempty one
    # lists all transmitted rungs, but cannot tell us their order.
    sent = set()
    for entry in call["sent_rungs"].split():
        rung, _, count = entry.partition("=")
        require(rung_code(rung) and positive(count) and int(rung) not in sent,
                f"invalid sent_rungs at seed {call['seed']}")
        sent.add(int(rung))
    seed = call["seed"]
    initial = summary["initial_rung"]
    start = declared_start(call, initial)
    # Older fixed sweeps give only the histogram. Never infer order from it.
    if initial == "auto" or "picked_rung" in call or "first_sent_rung" in call:
        require("picked_rung" in call and "first_sent_rung" in call,
                f"incomplete starting rung columns at seed {seed}")
        first = call["first_sent_rung"]
        require(first or not (sent or delivered), f"missing first_sent_rung at seed {seed}")
        if first:
            # A first burst's rung is the caller's own choice, before any pick.
            early = opened_by_burst(call)
            require(early or call["connect_s"], f"DATA without a connection at seed {seed}")
            require(rung_code(first) and (early or int(first) == start),
                    f"wrong first DATA rung at seed {seed}")
            require(not (early and sent) or int(first) in sent,
                    f"first burst's rung absent from sent_rungs at seed {seed}")
    if sent and not opened_by_burst(call):
        require(start in sent, f"initial rung absent from sent_rungs at seed {seed}")


def short_attempts(summary):
    # Reports without either count come from the long-call-only plan.
    if "caller_short" not in summary and "callee_short" not in summary:
        return 0, 0
    counts = summary.get("caller_short", ""), summary.get("callee_short", "")
    require(all(s.isascii() and s.isdecimal() and int(s) <= 2**31 - 1 for s in counts),
            "invalid short attempt counts")
    return int(counts[0]), int(counts[1])


def check_handshake(call, summary):
    caller, callee = short_attempts(summary)
    if "caller_short" not in summary:
        require("short_done" not in call and "fallback" not in call, "missing short attempt counts")
        return
    flags = call.get("short_done"), call.get("fallback"), call.get("first_burst", "0")
    require(all(f in ("0", "1") for f in flags), "invalid handshake flags")
    short, fallback, early = (f == "1" for f in flags)
    if early:
        require(caller and callee and call.get("first_sent_rung"), "invalid first burst")
    connected = bool(call["connect_s"])
    if short:
        require(caller and callee and connected and not fallback, "invalid short connection")
    if fallback:
        require(caller, "fallback without short attempt")
    if caller and connected:
        require(short or fallback, "unreported handshake")


def check_layout(call, summary):
    # The earliest sweeps omit lengths. Before callsign items, stream_bytes
    # reports the encoded file alone even when the caller never connected.
    if not {"stream_bytes", "item_bytes", "header_bytes"}.intersection(call):
        return
    size = call.get("item_bytes", call.get("stream_bytes", ""))
    require(positive(size) and positive(call.get("header_bytes", "")), "incomplete stream layout")
    item, header = int(size), int(call["header_bytes"])
    raw = int(summary["file_bytes"]) + 8  # Content length and CRC, four bytes each.
    require(8 < raw <= 1 << 24 and ((header == 8 and item == raw) or
                                   (header == 12 and header < item < raw)),
            "invalid stream layout")
    if "item_bytes" in call:
        require("short_done" in call, "missing handshake for stream layout")
        # link.md, The stream. A short caller prepends an 8-byte header and 10 packed bytes, and
        # so does one that opened with a first burst, however it connected, if it did.
        early = opened_by_burst(call)
        prefix = 18 if call["short_done"] == "1" or early else 0
        total = item + prefix if call["connect_s"] or early else 0
        require(total <= 1 << 24 and call.get("stream_bytes") == str(total),
                "stream layout disagrees with setup")
        require(total or not call["sent_rungs"], "DATA without a connection")


def paired_layout(record):
    # Match the source item even when one arm takes a fallback or fails setup.
    field = "item_bytes" if "item_bytes" in record else "stream_bytes"
    return field, record.get(field), record.get("header_bytes")


def call_values(call, summary):
    """Check the row against its own arm before comparing or scoring it."""
    check_handshake(call, summary)
    for key in ("arm", "policy"):
        require(call.get(key) == summary[key], f"wrong call {key} at seed {call['seed']}")
    seconds = float(call["elapsed_s"])
    size = int(call["delivered_bytes"])
    require(size in (0, int(summary["file_bytes"])), "invalid delivery size or partial file")
    require(math.isfinite(seconds) and seconds > 0, "invalid duration")
    # The deadline is a positive signed 64-bit SampleTime on the air clock. The sweep
    # writes 17 digits, so compare seconds directly, preserving fractional card edges.
    limit = summary.get("timeout_samples", "")
    require(len(limit) <= 19 and positive(limit) and not limit.startswith("0") and
            int(limit) < 1 << 63, "invalid timeout_samples")
    require(seconds <= float(limit) / 48000, f"elapsed_s past deadline at seed {call['seed']}")
    if call["connect_s"] == "":
        require(size == 0, "missing connect_s for delivery")
    else:
        require(0 <= float(call["connect_s"]) <= seconds, "invalid connect_s")
    # Sweeps before the transfer span have no column; a row that has it carries it exactly
    # when the file was delivered.
    if "transfer_s" in call:
        require((call["transfer_s"] != "") == (size != 0), "transfer_s disagrees with delivery")
        if size:
            require(0 < float(call["transfer_s"]) <= seconds, "invalid transfer_s")
            # Connected plus the transfer is the sender's FileSent, which the call's end follows
            # (each a count of 48 kHz samples: half a sample covers rounding).
            require(float(call["connect_s"]) + float(call["transfer_s"]) <= seconds + 0.5 / 48000,
                    "transfer ends after the call")
    check_layout(call, summary)
    check_sent_rungs(call, summary, size)
    return seconds, size


class Call(NamedTuple):
    rate: float
    elapsed_s: float
    trace: str
    pick: Optional[int]
    record: dict


def load(root, arm):
    cells = {}
    for index, row in enumerate(rows(root / "summary.csv")):
        cell = cell_of(row)
        require(cell not in cells, "duplicate cell")
        require(row["arm"] == arm and row["policy"], "wrong arm or missing policy")
        auto = row["initial_rung"] == "auto"  # the answerer picks: no first rung's raw rate
        require(all(row[k] for k in SETTINGS if k != "raw_bps" or not auto), "missing settings")
        require(auto == (row["raw_bps"] == ""), "raw_bps is the first rung's, none for auto")
        require(int(row["file_bytes"]) > 0 and int(row["seeds"]) >= 5, "invalid plan")
        cells[cell] = (index, row, {})
    require(cells, "no cells")
    for call in rows(root / "calls.csv"):
        cell = cell_of(call)
        require(cell in cells, "unexpected cell")
        index, row, calls = cells[cell]
        seed = int(call["seed"])
        first = int(row["first_seed"])
        require(int(call["cell"]) == index, "wrong cell")
        require(call.get("geometry") == row["geometry"], "wrong call geometry")
        require(first <= seed < first + int(row["seeds"]), "unexpected seed")
        require(seed not in calls, "duplicate seed")
        seconds, size = call_values(call, row)
        rate = 8 * size / seconds
        require(math.isfinite(rate), "invalid rate")
        pick = int(call["picked_rung"]) if call.get("picked_rung") else None
        calls[seed] = Call(rate, seconds, trace_of(call, row), pick, call)
    for _, row, calls in cells.values():
        require(len(calls) == int(row["seeds"]), "missing seed")
    return cells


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


def estimate(values):
    n = len(values)
    draws = sorted(sum(map(values.__getitem__, draw)) / n for draw in indices(n))
    # Nearest ranks for the central 95%, as in the per-arm reports.
    return sum(values) / n, draws[DRAWS // 40 - 1], draws[DRAWS - DRAWS // 40 - 1]


def match(left, right, varying=None):
    """Match a cell by seed. Changing the window can change the automatic pick via fullRate."""
    _, a, calls_a = left
    _, b, calls_b = right
    require(short_attempts(a) == short_attempts(b), "different short attempt counts")
    # The first rung determines its raw ceiling. An automatic start has no fixed ceiling.
    for key in SETTINGS:
        if key != varying and not (varying == "initial_rung" and key == "raw_bps"):
            require(a[key] == b[key], f"different {key} at {cell_of(a)}")
    require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
    audit = audit_status(a, (v.elapsed_s for v in calls_a.values()))
    other = audit_status(b, (v.elapsed_s for v in calls_b.values()))
    require(audit == other, "cannot mix preview and audited runs")
    matched = []
    for seed in sorted(calls_a):
        x, y = calls_a[seed], calls_b[seed]
        require(paired_layout(x.record) == paired_layout(y.record),
                f"different stream layout at seed {seed}")
        require(x.trace == y.trace, f"different slow-fade trace at seed {seed}")
        # A fallback reads a different chirp and its one-burst pick prices a shorter stream.
        # Only a checked callsign layout can explain this difference in paired auto starts.
        changed_setup = ("item_bytes" in x.record and
                         x.record["short_done"] != y.record["short_done"])
        if (varying != "ofdm_window" and not changed_setup and
                x.pick is not None and y.pick is not None):
            require(x.pick == y.pick, f"different picks at seed {seed}")
        matched.append((seed, x, y))
    return audit, matched


def compare(hold, commands):
    left = load(hold, "hold")
    right = load(commands, "commands")
    require(left.keys() == right.keys(), "different cells")
    pairs, summaries = [], []
    for key in left:
        snr, *cell = key
        a, b = left[key][1], right[key][1]
        audit, matched = match(left[key], right[key])
        rates, elapsed = [], []
        for seed, x, y in matched:
            rates.append(y.rate - x.rate)
            elapsed.append(y.elapsed_s - x.elapsed_s)
            pairs.append((snr, seed, rates[-1], elapsed[-1], audit, *cell))
        summaries.append((snr, *(a[k] for k in SETTINGS), *short_attempts(a), a["policy"], b["policy"],
                          *estimate(rates), *estimate(elapsed), audit, *cell))
    return pairs, summaries


def write(path, fields, data):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(fields)
        writer.writerows(data)


def report(hold, commands, out):
    pairs, summaries = compare(hold, commands)
    out.mkdir()
    write(out / "pairs.csv", ("snr_db", "seed", "delta_bps", "delta_elapsed_s", "audit", *CELL),
          pairs)
    write(out / "summary.csv",
          ("snr_db", *SETTINGS, "caller_short", "callee_short",
           "hold_policy", "commands_policy", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s", "audit", *CELL), summaries)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: paired_calls.py HOLD_DIRECTORY COMMANDS_DIRECTORY NEW_DIRECTORY")
    try:
        report(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"paired_calls: {error}")
