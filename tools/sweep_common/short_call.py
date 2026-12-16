#!/usr/bin/env python3
"""Short-call outcomes for code choice, paired message time and first-burst coverage.
See docs/design/tools.md for the CSV, pairing rules and the order of the bootstrap states."""
import argparse
import contextlib
import csv
import io
import itertools
import math
import os
import sys
from collections import Counter, defaultdict, namedtuple
from fractions import Fraction

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import sweep_statistics as stats  # noqa: E402
import short_manifest as manifest  # noqa: E402
from short_manifest import (CHANNELS, CODE_CELLS, FULL, GRID, MESSAGE, PRIMARY,  # noqa: E402
                            SHORT, TRANSFER, unsigned as integer)

HEADER = (
    "run,file_bytes,cell,channel,snr_db,dial_hz,clock_ppm,keying,caller_short,callee_short,"
    "contention,seed,call,delivered,time_s,fallback,short_done,same_setup,caller_identified,"
    "reached_intended,delivered_once,early_filesent,idle_60s,unintended_bytes,false_filesent,"
    "ident_rekeys,retries,airtime_caller_s,airtime_callee_s,f3_reading,f3_named,f3_sent,"
    "f3_decoded,f4_reading,f4_named,f4_sent,f4_decoded,burst1_rung,burst1_named,burst1_decoded"
).split(",")
Row = namedtuple("Row", HEADER)
Score = namedtuple("Score", "result decoded counted lower95")
Cell = namedtuple("Cell", "differences losses unsafe")
PASS, FAIL, SHORTFALL = "PASS", "FAIL", "INCONCLUSIVE"


def number(text):
    value = float(text)
    if not math.isfinite(value) or "_" in text:
        raise ValueError("invalid measurement")
    return value


def seconds(text):
    """Read the writer's whole milliseconds as an exact number of seconds."""
    whole, dot, part = text.partition(".")
    if dot and (not part or part[3:].strip("0")):
        raise ValueError("expected whole milliseconds")
    return Fraction(integer(whole) * 1000 + integer(part[:3].ljust(3, "0")), 1000)


def flag(text):
    if text not in ("0", "1"):
        raise ValueError(f"expected 0 or 1, got {text!r}")
    return int(text)


def frame(fields):
    if fields == [""] * 4:
        return [None] * 4
    reading, named, sent, decoded = fields
    if named not in ("224", "336") or sent not in ("224", "336"):
        raise ValueError("incomplete frame or unknown code")
    return [number(reading), int(named), int(sent), flag(decoded)]


def parse(fields):
    if len(fields) != len(HEADER):
        raise ValueError("wrong column count")
    row = Row(*fields)
    if not row.run.strip():
        raise ValueError("missing run")
    size = integer(row.file_bytes)
    if size not in (MESSAGE, TRANSFER):
        raise ValueError("expected a 256-byte message or a 4096-byte transfer")
    if flag(row.delivered) != bool(row.time_s):
        raise ValueError("time_s is required exactly when delivered")
    burst = [None] * 3
    if any(fields[37:]):
        burst = [integer(row.burst1_rung), flag(row.burst1_named), flag(row.burst1_decoded)]
    elapsed = seconds(row.time_s or "0")
    if row.delivered == "1" and elapsed <= 0:
        raise ValueError("nonpositive delivery time")
    r = Row(row.run, size, row.cell, row.channel, *map(number, fields[4:7]), row.keying,
            flag(row.caller_short), flag(row.callee_short), row.contention, integer(row.seed),
            flag(row.call), flag(row.delivered), elapsed, *map(flag, fields[15:23]),
            integer(row.unintended_bytes), flag(row.false_filesent), integer(row.ident_rekeys),
            integer(row.retries), seconds(row.airtime_caller_s), seconds(row.airtime_callee_s),
            *frame(fields[29:33]), *frame(fields[33:37]), *burst)
    required = r.same_setup, r.caller_identified, r.reached_intended, r.delivered_once, r.idle_60s
    if r.delivered and (not all(required) or r.early_filesent):
        raise ValueError("delivered contradicts the call checks")
    return r


def arm(r):
    return r.caller_short, r.callee_short


def point(r):
    return r.channel, r.snr_db, r.dial_hz, r.clock_ppm, r.keying, r.contention


def read(paths):
    """A seed belongs to just one trial across files. Arms and both calls share that trial."""
    seeds, rows = {}, {}
    for path in paths:
        with open(path, newline="", encoding="utf-8") as file:
            reader = csv.reader(file, strict=True)
            try:
                if next(reader, None) != HEADER:
                    raise ValueError("wrong header")
                for fields in reader:
                    r = parse(fields)
                    validate(r)
                    cell = r.file_bytes, r.cell
                    if seeds.setdefault(r.seed, cell) != cell:
                        raise ValueError("seed reused across trials")
                    key = r.file_bytes, r.cell, r.seed, r.call, arm(r)
                    if key in rows:
                        raise ValueError("duplicate arm")
                    rows[key] = r
            except (ValueError, csv.Error) as error:
                raise ValueError(f"{path}:{reader.line_num}: {error}") from error
    if not rows:
        raise ValueError("no outcomes")
    return [rows[key] for key in sorted(rows)]


def validate(r):
    cell = r.cell.removeprefix("topup_")
    arms, calls = manifest.layout(r.file_bytes, r.cell)
    if point(r) != GRID[cell][:-1] or arm(r) not in arms:
        raise ValueError(f"{r.cell}: unexpected settings or arm")
    if r.call >= calls:
        raise ValueError(f"{r.cell}: unexpected call")


def top_up(r):
    return r.cell.startswith("topup_")


def paired(rows):
    """Group by cell then whole seed, retaining each call's full and experimental arms."""
    groups = defaultdict(dict)
    for r in rows:
        groups[r.cell, r.seed, r.call][arm(r)] = r
    cells = {}
    for (cell, seed, call), pair in groups.items():
        other = GRID[cell][-1]
        if pair.keys() != {FULL, other}:
            raise ValueError(f"{cell} seed {seed} call {call}: expected full and experiment")
        calls = cells.setdefault(cell, {}).setdefault(seed, [])
        if call != len(calls):
            raise ValueError(f"{cell} seed {seed}: missing first call")
        calls.append((pair[FULL], pair[other]))
    for cell, runs in cells.items():
        for seed, calls in runs.items():
            needed = 1 if calls[0][0].contention == "none" else 2
            if len(calls) != needed:
                raise ValueError(f"{cell} seed {seed}: expected {needed} calls")
            # Each arm's two calls were on the same simulated air in one run.
            if needed == 2 and any(a.run != b.run for a, b in zip(calls[0], calls[1])):
                raise ValueError(f"{cell} seed {seed}: contention calls from different runs")
    return {cell: cells[cell] for cell in GRID if cell in cells}


def coverage(outcomes, size, target):
    """Stop at the fixed sample size. Missing observations cannot earn a pass."""
    first = outcomes[:size]
    k, n = sum(first), len(first)
    low = stats.clopper_pearson_lower(k, n) if n else 0
    result = SHORTFALL if n < size else PASS if low >= target else FAIL
    return Score(result, k, n, f"{low:.6f}" if n else "-")


def verdict(results):
    if FAIL in results:
        return FAIL
    return SHORTFALL if SHORTFALL in results else PASS


def next_topup(counts, named):
    """Rank on the 20 main runs per cell. The first maximum wins in Q4 protocol order."""
    for channel in CHANNELS:
        pending = [frame for frame in (3, 4) if len(counts[channel, frame]) < 60]
        if pending:
            cells = (c for c in CODE_CELLS if GRID[c][0] == channel)
            best = max(cells, key=lambda c: sum(named[c, f] for f in pending))
            return "topup_" + best
    return None


def code_choice(rows):
    counts = defaultdict(list)
    named = Counter()
    main = Counter(r.cell for r in rows if arm(r) == SHORT and not top_up(r))
    complete = all(main[c] == 20 for c in CODE_CELLS)
    extra = {r.seed for r in rows if top_up(r)}
    if len(extra) > 1000:
        raise ValueError("too many top-up seeds")
    for r in sorted(rows, key=lambda r: (top_up(r), r.seed, r.call)):
        if arm(r) != SHORT or r.contention != "none":
            continue
        if top_up(r):
            if not complete:
                break  # Main rows sort first. A partial grid cannot rank the extras.
            expected = next_topup(counts, named)
            if not expected:
                raise ValueError(f"{r.cell} seed {r.seed}: all strata full")
            if r.cell != expected:
                raise ValueError(f"{r.cell} seed {r.seed}: expected {expected}")
        for frame, code, sent, decoded in ((3, r.f3_named, r.f3_sent, r.f3_decoded),
                                           (4, r.f4_named, r.f4_sent, r.f4_decoded)):
            if code == 224:
                if not top_up(r):
                    named[r.cell, frame] += 1
                counts[r.channel, frame].append(sent == 224 and decoded)
    results = [] if complete else [SHORTFALL]
    print("Q3 channel frame result decoded counted lower95")
    for channel in CHANNELS:
        for frame_id in (3, 4):
            score = coverage(counts[channel, frame_id], 60, 0.90)
            results.append(score.result)
            print("Q3", channel, frame_id, *score)
    return verdict(results)


def capped(row):
    return min(row.time_s, 300) if row.delivered else 300


def interval(cells, states):
    state = next(states)
    if state > stats.MASK_64:
        raise ValueError("bootstrap state overflow")
    result = stats.stratified_paired_interval(cells, state)
    print(*(f"{float(x):.6g}" for x in (result.estimate, result.low_025, result.high_975)), state)
    return result


def totals(rows):
    """Failures and total keyed seconds, retries and Ident re-keys over this arm."""
    return (sum(not r.delivered for r in rows), float(sum(r.airtime_caller_s for r in rows)),
            float(sum(r.airtime_callee_s for r in rows)), sum(r.retries for r in rows),
            sum(r.ident_rekeys for r in rows))


def cell_report(cell, runs, states):
    # Keep both contention calls together when resampling. A loss on either counts in its own
    # right, even if another call on the same seed gained a delivery.
    pairs = [pair for calls in runs.values() for pair in calls]
    full, short = zip(*pairs)
    losses = sum(a.delivered and not b.delivered for a, b in pairs)
    unsafe = sum(bool(r.unintended_bytes or r.false_filesent) for r in full + short)
    fallback = [capped(b) - capped(a) for a, b in pairs if b.fallback]
    cost = f"{float(sum(fallback) / len(fallback)):.6g}" if fallback else "-"
    diffs = [Fraction(sum(capped(b) - capped(a) for a, b in calls), len(calls))
             for calls in runs.values()]
    print("Q4", cell, short[0].contention, len(pairs), losses, unsafe, len(fallback), cost,
          *totals(full), *totals(short), end=" ")
    interval([diffs], states)
    return Cell(diffs, losses, unsafe)


def delivery(cells, states):
    primary = []
    losses = violations = 0
    print("Q4 cell contention calls lost unsafe fallbacks cost_s",
          "full_fail caller_s callee_s retries rekeys short_fail caller_s callee_s retries rekeys",
          "mean_s low025 high975 state")
    for cell, runs in cells.items():
        if len(runs) > 20:
            raise ValueError(f"{cell}: more than 20 seeds")
        record = cell_report(cell, runs, states)
        violations += record.losses + record.unsafe
        if cell in PRIMARY:
            primary.append(record.differences)
            losses += record.losses
    total = sum(map(len, primary))
    if total:
        print("Q4 primary lost", losses, "of", total, "upper95",
              f"{stats.clopper_pearson_upper(losses, total):.8g}")
    if cells.keys() != GRID.keys() or any(len(runs) != 20 for runs in cells.values()):
        return FAIL if violations else SHORTFALL
    print("Q4 primary mean_s low025 high975 state", end=" ")
    result = interval(primary, states)
    return PASS if not violations and result.high_975 < 0 else FAIL


def goodput(r):
    return Fraction(8 * r.file_bytes, r.time_s) if r.delivered else Fraction(0)


def first_message(cells):
    """After a rung refit, score the paired 4 KB deliveries once, without a time claim."""
    if cells.keys() - set(CODE_CELLS):
        raise ValueError("unexpected first-message cell")
    print("Q4 first_message cell pairs lost unsafe")
    total = lost = unsafe = 0
    for cell, runs in cells.items():
        pairs = [calls[0] for calls in runs.values()]
        if any(r.file_bytes != TRANSFER for pair in pairs for r in pair):
            raise ValueError("expected 4096-byte paired transfers")
        losses = sum(a.delivered and not b.delivered for a, b in pairs)
        violations = sum(bool(r.unintended_bytes or r.false_filesent)
                         for pair in pairs for r in pair)
        print("Q4 first_message", cell, len(pairs), losses, violations)
        lost += losses
        unsafe += violations
        total += len(pairs)
    print("Q4 first_message pooled", total, lost, unsafe)
    if lost or unsafe:
        return FAIL
    return PASS if cells.keys() == set(CODE_CELLS) else SHORTFALL


def first_burst(cells, states):
    bursts, shifts = defaultdict(list), defaultdict(list)
    for cell, runs in cells.items():
        diffs = []
        for seed, calls in runs.items():
            a, b = calls[0]
            diffs.append(goodput(b) - goodput(a))
            if arm(b) == SHORT and b.burst1_named and b.short_done and not b.fallback:
                bursts[b.channel].append((seed, b.burst1_decoded))
        shifts[GRID[cell][0]].append(diffs)
    print("Q5 channel result decoded counted lower95 pairs mean_bps low025 high975 state")
    results = []
    for channel in CHANNELS:
        score = coverage([bit for _, bit in sorted(bursts[channel])], 100, 0.85)
        results.append(score.result)
        diffs = shifts[channel]
        print("Q5", channel, *score, sum(map(len, diffs)), end=" ")
        if diffs:
            interval(diffs, states)
        else:
            print("- - - -")
    if cells.keys() != set(CODE_CELLS):
        results.append(SHORTFALL)
    return verdict(results)


def analyze(rows, state, plan, expected=None):
    phase = manifest.check(plan, rows)
    if expected is not None and phase != expected:
        raise ValueError("manifest does not match the requested phase")
    if phase and not manifest.bootstrap_fits(phase, state):
        raise ValueError("insufficient bootstrap seeds in the registered range")
    states = itertools.count(state)
    messages = [r for r in rows if r.file_bytes == MESSAGE]
    transfer = [r for r in rows if r.file_bytes == TRANSFER]
    if messages:
        cells = paired([r for r in messages if not top_up(r)])
        result = code_choice(messages)
        print("Q3", result)
        if phase is None or result == PASS:
            print("Q4", delivery(cells, states))
    if transfer:
        cells = paired(transfer)
        if phase == "after_margin":
            print("Q4 first message", first_message(cells))
        print("Q5", first_burst(cells, states))


def report(paths, state, roster, expected=None):
    """Buffer both verdicts so a later error cannot publish a partial result."""
    with contextlib.redirect_stdout(io.StringIO()) as output:
        with open(roster, newline="", encoding="utf-8") as source:
            analyze(read(paths), state, source, expected)
    return output.getvalue()


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--state", required=True, action="append", help="first bootstrap state")
    parser.add_argument("--manifest", required=True, action="append", help="planned trial CSV")
    parser.add_argument("files", nargs="+", help="outcomes from one study phase")
    args = parser.parse_args()
    state = stats.state_of(args.state[0]) if len(args.state) == 1 else None
    if len(args.manifest) != 1:
        parser.error("expected one manifest")
    if state is None:
        parser.error("invalid bootstrap state")
    try:
        print(report(args.files, state, args.manifest[0]), end="")
    except (OSError, ValueError, OverflowError) as error:
        print(f"short_call: {error}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
