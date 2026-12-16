"""Shared synthetic rows for the short-call study tests."""
import csv
import io
from fractions import Fraction
from pathlib import Path

import short_call as study
import short_manifest as manifest
import short_plan as plan

CASES = Path(__file__).with_name("short_call_cases.csv")


def fixture_plan(rows):
    """Supply a plan for existing score fixtures. Roster tests use independent files."""
    trials = sorted({(r.file_bytes, r.cell, r.seed) for r in rows})
    blocks = (plan.Block(size, cell, seed, 1) for size, cell, seed in trials)
    return io.StringIO(plan.roster(blocks))


def write_rows(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(study.HEADER)
        for row in rows:
            if not row.delivered and row.time_s == 0:
                row = row._replace(time_s=None)
            writer.writerow(f"{float(x):.3f}" if isinstance(x, Fraction) else x for x in row)


def results(blocks, base, change):
    for size, cell, start, count in blocks:
        key = cell.removeprefix("topup_")
        channel, snr, dial, ppm, mode, scene, _ = manifest.GRID[key]
        arms, calls = manifest.layout(size, cell)
        for seed in range(start, start + count):
            for a, b in arms:
                for call in range(calls):
                    row = base._replace(file_bytes=size, cell=cell, seed=seed, call=call,
                                        channel=channel, snr_db=snr, dial_hz=dial, clock_ppm=ppm,
                                        keying=mode, contention=scene, caller_short=a,
                                        callee_short=b)
                    yield change(row)


def walk(generator, base, change):
    all_blocks, rows = [], []
    blocks = next(generator)
    while True:
        all_blocks.extend(blocks)
        batch = list(results(blocks, base, change))
        rows.extend(batch)
        try:
            blocks = generator.send(batch)
        except StopIteration:
            break
    manifest.check(io.StringIO(plan.roster(all_blocks)), rows)
    return all_blocks, rows
