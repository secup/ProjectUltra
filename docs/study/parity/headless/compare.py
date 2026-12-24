"""Compare matched calls in each planned cell.

Run python -I -B compare.py PLAN.csv RESULTS NEW.csv. The first plan row names
RESULTS/0/{v1,v2}, the second RESULTS/1/{v1,v2}, and so on. Keep the plan
separate from the results. Use a fresh root and the same pair of builds for
the entire plan. No cell selection, tuning or pass threshold belongs here.

Whole-call goodput is unique delivered payload bits divided by all elapsed
airtime, including failures. Compressible application bytes are not air bits.
The two conditional clocks compare only joint connections or joint deliveries.
Default deltas are v2 minus v1. With --builds the two v1 controls must agree
and deltas are candidate v2 minus base v2. Empty estimates lack observations
or replicates.
"""

import csv
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evidence import Case, HZ, read_pair, require

CELL = "kind bytes band fading snr_db dial_hz if_filter costs timeout_s".split()
PLAN = CELL + ["seed"]


def plan(path):
    cells = {}
    with path.open(encoding="utf-8", newline="") as source:
        rows = csv.reader(source, strict=True)
        require(next(rows, None) == PLAN, "wrong plan header")
        for index, row in enumerate(rows):
            require(len(row) == len(PLAN), f"wrong plan row {index}")
            kind, size, band, fading, snr, dial, if_filter, costs, timeout, seed = row
            case = Case(kind, int(size), int(seed), band, fading, float(snr), float(dial),
                        if_filter, costs, int(timeout) * HZ)
            key = (kind, case.size, band, fading, case.snr_db, case.dial_hz, if_filter, costs,
                   case.limit // HZ)
            group = cells.setdefault(key, {})
            require(case.seed not in group, f"duplicate seed in cell at row {index}")
            group[case.seed] = index, case
    require(cells and all(len(g) >= 5 for g in cells.values()), "need five seeds per cell")
    return cells


def rate(items, bits):
    delivered = sum(x.delivered for x in items)
    # Keep time in integer samples until division, including when deleting
    # a long failed call from a cell with only short successes left.
    samples = [round(x.elapsed_s * HZ) for x in items]
    total = sum(samples)
    scaled = bits * HZ
    deleted = [scaled * (delivered - x.delivered) / (total - t)
               for x, t in zip(items, samples)]
    return scaled * delivered / total, deleted, total / HZ


def change(row, name, pairs, names):
    joint = [(a, b) for a, b in pairs if a is not None and b is not None]
    deltas = [b - a for a, b in joint]
    n = len(deltas)
    row[name + "_pairs"] = n
    row[name + "_" + names[0]] = statistics.mean(a for a, _ in joint) if n else None
    row[name + "_" + names[1]] = statistics.mean(b for _, b in joint) if n else None
    row[name + "_delta"] = statistics.mean(deltas) if n else None
    row[name + "_se"] = statistics.stdev(deltas) / math.sqrt(n) if n > 1 else None


def clocks(row, key, group, a, b, names):
    left, right = names
    for name, calls in ((left, a), (right, b)):
        row[name + "_failed"] = sum(not x.delivered for x in calls)
        row[name + "_timeout"] = sum(x.timeout for x in calls)
        row[name + "_connected"] = sum(x.connect_s is not None for x in calls)
    for label, flag in (("gain", 1), ("loss", -1)):
        row[label + "_seeds"] = " ".join(str(s) for s, x, y in zip(group, a, b)
                                         if y.delivered - x.delivered == flag)
    old, leave_a, seconds_a = rate(a, key[1] * 8)
    new, leave_b, seconds_b = rate(b, key[1] * 8)
    # Delete the same channel realization on each side of the rate difference.
    leave = [y - x for x, y in zip(leave_a, leave_b)]
    row[left + "_seconds"], row[right + "_seconds"] = seconds_a, seconds_b
    row[left + "_bps"], row[right + "_bps"] = old, new
    row.update(bps_delta=new - old, bps_se=math.sqrt(len(group) - 1) * statistics.pstdev(leave))
    for field in ("delivered", "connect_s", "transfer_s", "transfer_bps"):
        change(row, field, ((getattr(x, field), getattr(y, field)) for x, y in zip(a, b)), names)
    change(row, "joint_elapsed_s", ((x.elapsed_s, y.elapsed_s) for x, y in zip(a, b)
                                    if x.delivered and y.delivered), names)


def charged_time(row, limit, a, b, names):
    # An early failure must never count as a fast delivery.
    def charged(call):
        return call.elapsed_s if call.delivered else limit

    change(row, "charged_s", ((charged(x), charged(y)) for x, y in zip(a, b)), names)


def call_pair(root, index, case):
    folder = root / str(index)
    require({p.name for p in folder.iterdir()} == {"v1", "v2"},
            f"missing or extra generation in {index}")
    return read_pair(folder / "v1", folder / "v2", case)


def traffic(row, name, items, calls):
    row[name + "_short"] = sum(x.mode == "short" for x in items)
    row[name + "_burst"] = sum(x.mode == "burst" for x in items)
    row[name + "_fallback_attempts"] = sum(x.fallback for x in items)
    row[name + "_data_turns"] = sum(sum(x.bursts) for x in items)
    row[name + "_members"] = sum(sum(x.members) for x in items)
    row[name + "_capacity_bytes"] = sum(x.capacity for x in items)
    row[name + "_delivered_stream_bytes"] = sum(x.stream_bytes for x, y in zip(items, calls)
                                               if y.delivered)


def choices(row, name, items):
    saved = [x.saved_bytes for x in items if x.saved_bytes is not None]
    row[name + "_compressed"] = sum(amount > 0 for amount in saved)
    row[name + "_saved_bytes"] = sum(saved)
    row[name + "_picked_robust"] = sum(1 <= x.picked <= 3 for x in items)
    row[name + "_picked_ofdm"] = sum(x.picked >= 4 for x in items)
    row[name + "_changed_first"] = sum(bool(x.first_sent) and x.picked != x.first_sent
                                      for x in items)
    row[name + "_first_robust"] = sum(1 <= x.first_sent <= 3 for x in items)
    row[name + "_first_ofdm"] = sum(x.first_sent >= 4 for x in items)


def summarize(key, group, root):
    a, b, setup = [], [], []
    for index, case in group.values():
        old, new, info = call_pair(root, index, case)
        a.append(old)
        b.append(new)
        setup.append(info)

    row = dict(zip(CELL, key))
    n = len(group)
    # Keep the actual set of DATA modes, including crossings and retries.
    # Rates below these columns use application bytes after decompression.
    raw = sorted({(i, bps) for x in setup for i, bps in enumerate(x.raw_bps, 1) if bps})
    profiles = sorted({mode for x in a for mode in x.v1.modes})
    row.update(v1_raw_bps=" ".join(f"{w}/{m}/{r}/{n}cw={rate:.12g}"
                                   for w, m, r, n, rate, _ in profiles),
               v1_block_bps=" ".join(f"{w}/{m}/{r}/{n}cw={rate:.12g}"
                                     for w, m, r, n, _, rate in profiles),
               v2_shannon_bps=setup[0].shannon_bps,
               v2_raw_bps=" ".join(f"R{i}={bps:.12g}" for i, bps in raw),
               pairs=n, seeds=" ".join(map(str, group)))
    names = ("v1", "v2")
    clocks(row, key, group, a, b, names)
    row.update(v1_data_turns=sum(x.v1.turns for x in a),
               v1_members=sum(x.v1.members for x in a),
               v1_pads=sum(x.v1.pads for x in a),
               v1_incomplete=sum(x.v1.incomplete for x in a),
               v1_capacity_bytes=sum(x.v1.capacity for x in a))
    traffic(row, "v2", setup, b)
    charged_time(row, key[-1], a, b, names)
    choices(row, "v2", setup)
    return row


def same_control(left, right, index):
    # Compare the actual records, including the playout levels. Two valid v1
    # calls with the same elapsed time could have used different waveforms.
    for name in ("call.csv", "v1_data.csv", "levels.csv"):
        path = Path(str(index)) / "v1" / name
        with (left / path).open("rb") as a, (right / path).open("rb") as b:
            while True:
                block = a.read(65536)
                require(block == b.read(65536), f"v1 control differs at {index}/{name}")
                if not block:
                    break


def summarize_builds(key, group, base, candidate):
    a, b, first, second = [], [], [], []
    for index, case in group.values():
        _, x, before = call_pair(base, index, case)
        _, y, after = call_pair(candidate, index, case)
        same_control(base, candidate, index)
        a.append(x)
        b.append(y)
        first.append(before)
        second.append(after)

    row = dict(zip(CELL, key))
    row.update(pairs=len(group), seeds=" ".join(map(str, group)))
    names = ("base", "candidate")
    clocks(row, key, group, a, b, names)
    charged_time(row, key[-1], a, b, names)
    for name, items, calls in zip(names, (first, second), (a, b)):
        traffic(row, name, items, calls)
        choices(row, name, items)
    # A missing first burst is distinct from a change of waveform. Keep both
    # observations in the delivery comparison, and report their seeds here.
    row["first_changes"] = " ".join(f"{s}={x.first_sent}>{y.first_sent}"
                                    for s, x, y in zip(group, first, second)
                                    if x.first_sent != y.first_sent)
    return row


def comparison(manifest, roots, output, summary):
    cells = plan(manifest)
    expected = {str(i) for i in range(sum(map(len, cells.values())))}
    for root in roots:
        require({p.name for p in root.iterdir()} == expected, "incomplete or extra results")
    rows = [summary(key, group, *roots) for key, group in cells.items()]
    with output.open("x", encoding="utf-8", newline="") as target:
        writer = csv.DictWriter(target, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def compare(manifest, root, output):
    comparison(manifest, (root,), output, summarize)


def compare_builds(manifest, base, candidate, output):
    require(not base.samefile(candidate), "a build cannot be compared with itself")
    comparison(manifest, (base, candidate), output, summarize_builds)


if __name__ == "__main__":
    if len(sys.argv) == 6 and sys.argv[1] == "--builds":
        compare_builds(*map(Path, sys.argv[2:]))
    elif len(sys.argv) == 4 and sys.argv[1] != "--builds":
        compare(*map(Path, sys.argv[1:]))
    else:
        sys.exit("usage: compare.py PLAN.csv RESULTS NEW.csv\n"
                 "       compare.py --builds PLAN.csv BASE CANDIDATE NEW.csv")
