"""Compare matched calls in each planned wideband cell.

Run python -I -B compare.py PLAN.csv RESULTS NEW.csv. The first plan row names
RESULTS/0/{v1,v2}, the second RESULTS/1/{v1,v2}, and so on. Keep the plan
separate from the results. Use a fresh root and the same pair of builds for
the entire plan. No cell selection, tuning or pass threshold belongs here.

Whole-call goodput is unique delivered payload bits divided by all elapsed
airtime, including failures. Compressible application bytes are not air bits.
The two conditional clocks compare only joint connections or joint deliveries.
All deltas are v2 minus v1. Empty estimates lack observations or replicates.
"""

import csv
import math
from pathlib import Path
import statistics
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from evidence import Case, HZ, read_pair, require

CELL = "kind bytes fading snr_db dial_hz timeout_s".split()
PLAN = CELL + ["seed"]


def plan(path):
    cells = {}
    with path.open(encoding="utf-8", newline="") as source:
        rows = csv.reader(source, strict=True)
        require(next(rows, None) == PLAN, "wrong plan header")
        for index, row in enumerate(rows):
            require(len(row) == len(PLAN), f"wrong plan row {index}")
            kind, size, fading, snr, dial, timeout, seed = row
            case = Case(kind, int(size), int(seed), fading, float(snr), float(dial),
                        int(timeout) * HZ)
            key = kind, case.size, fading, case.snr_db, case.dial_hz, case.limit // HZ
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


def change(row, name, pairs):
    joint = [(a, b) for a, b in pairs if a is not None and b is not None]
    deltas = [b - a for a, b in joint]
    n = len(deltas)
    row[name + "_pairs"] = n
    row[name + "_v1"] = statistics.mean(a for a, _ in joint) if n else None
    row[name + "_v2"] = statistics.mean(b for _, b in joint) if n else None
    row[name + "_delta"] = statistics.mean(deltas) if n else None
    row[name + "_se"] = statistics.stdev(deltas) / math.sqrt(n) if n > 1 else None


def summarize(key, group, root):
    a, b, setup = [], [], []
    for index, case in group.values():
        folder = root / str(index)
        require({p.name for p in folder.iterdir()} == {"v1", "v2"},
                f"missing or extra generation in {index}")
        old, new, info = read_pair(folder / "v1", folder / "v2", case)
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
    for name, calls in (("v1", a), ("v2", b)):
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
    row.update(v1_seconds=seconds_a, v2_seconds=seconds_b, v1_bps=old, v2_bps=new,
               bps_delta=new - old, bps_se=math.sqrt(n - 1) * statistics.pstdev(leave))
    for field in ("delivered", "connect_s", "transfer_s", "transfer_bps"):
        change(row, field, ((getattr(x, field), getattr(y, field)) for x, y in zip(a, b)))
    change(row, "joint_elapsed_s", ((x.elapsed_s, y.elapsed_s) for x, y in zip(a, b)
                                    if x.delivered and y.delivered))
    row.update(v1_data_turns=sum(x.v1.turns for x in a),
               v1_members=sum(x.v1.members for x in a),
               v1_pads=sum(x.v1.pads for x in a),
               v1_incomplete=sum(x.v1.incomplete for x in a),
               v1_capacity_bytes=sum(x.v1.capacity for x in a),
               v2_short=sum(x.mode == "short" for x in setup),
               v2_fallback_attempts=sum(x.fallback for x in setup),
               v2_data_turns=sum(sum(x.bursts) for x in setup),
               v2_members=sum(sum(x.members) for x in setup),
               v2_capacity_bytes=sum(x.capacity for x in setup),
               v2_delivered_stream_bytes=sum(x.stream_bytes for x, y in zip(setup, b)
                                             if y.delivered))
    # Compare all requested pairs on the same deadline, including cells with no
    # joint successes. An early failure must never count as a fast delivery.
    def charged(call):
        return call.elapsed_s if call.delivered else key[-1]

    change(row, "charged_s", ((charged(x), charged(y)) for x, y in zip(a, b)))
    saved = [x.saved_bytes for x in setup if x.saved_bytes is not None]
    row.update(v2_compressed=sum(amount > 0 for amount in saved), v2_saved_bytes=sum(saved),
               v2_picked_robust=sum(1 <= x.picked <= 3 for x in setup),
               v2_picked_ofdm=sum(x.picked >= 4 for x in setup),
               v2_changed_first=sum(bool(x.first_sent) and x.picked != x.first_sent for x in setup),
               v2_first_robust=sum(1 <= x.first_sent <= 3 for x in setup),
               v2_first_ofdm=sum(x.first_sent >= 4 for x in setup))
    return row


def compare(manifest, root, output):
    cells = plan(manifest)
    count = sum(map(len, cells.values()))
    require({p.name for p in root.iterdir()} == {str(i) for i in range(count)},
            "incomplete or extra results")
    rows = [summarize(key, group, root) for key, group in cells.items()]
    with output.open("x", encoding="utf-8", newline="") as target:
        writer = csv.DictWriter(target, fieldnames=list(rows[0]), lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: compare.py PLAN.csv RESULTS NEW.csv")
    compare(*map(Path, sys.argv[1:]))
