#!/usr/bin/env python3
"""robust_fer --outcomes against its own rows: two arms on the same seeds (DQPSK R1/4 on AWGN at a
point between none and all decoded, and a point that decodes all), each point's lines in the file
counting what its row prints, frame f at seed + f, and tools/ofdm_fer/paired_outcomes.py pairing
the two arms frame by frame; two arms at different card clocks are two settings, never paired.

Usage: test_outcomes.py ROBUST_FER PAIRED_OUTCOMES WORK_DIR"""
import csv
import os
import subprocess
import sys

SNRS = ("-4", "3")
FRAMES, SEED = 12, 900001


def fail(message):
    print(f"test_outcomes: {message}", file=sys.stderr)
    sys.exit(1)


def main():
    tool, paired, work = sys.argv[1:4]
    os.makedirs(work, exist_ok=True)
    path = os.path.join(work, "outcomes.csv")
    if os.path.exists(path):
        os.remove(path)
    printed = {}
    for arm in ("a", "b"):
        run = subprocess.run([tool, "--rung", "3", "--snr-db", ",".join(SNRS), "--frames", str(FRAMES),
                              "--seed", str(SEED), "--jobs", "4", "--outcomes", path,
                              "--tx-label", arm], capture_output=True, text=True)
        if run.returncode != 0:
            fail(f"arm {arm}: exit {run.returncode}: {run.stderr}")
        for line in run.stdout.splitlines():
            cells = [c.strip() for c in line.split("|")]
            if len(cells) > 4 and cells[1].startswith("3 "):
                decoded, frames = cells[4].split("/")
                printed[(arm, cells[3])] = (int(decoded), int(frames))
    with open(path, newline="") as handle:
        rows = list(csv.DictReader(handle))
    for (arm, snr), (decoded, frames) in printed.items():
        lines = [r for r in rows if r["tx"] == arm and r["snr_db"] == snr]
        if len(lines) != frames or sum(int(r["decoded"]) for r in lines) != decoded:
            fail(f"arm {arm} at {snr} dB: {len(lines)} lines, row {decoded}/{frames}")
        if sorted(int(r["seed"]) for r in lines) != list(range(SEED, SEED + FRAMES)):
            fail(f"arm {arm} at {snr} dB: seeds are not seed + f")
    if len(printed) != 2 * len(SNRS) or len(rows) != 2 * len(SNRS) * FRAMES:
        fail(f"{len(printed)} rows printed, {len(rows)} lines")
    pair = subprocess.run([sys.executable, "-I", "-B", paired, "--arms", "a", "b", "--by", "tx",
                           "--shift", path], capture_output=True, text=True)
    if pair.returncode != 0:
        fail(f"paired_outcomes: exit {pair.returncode}: {pair.stderr}")
    # An arm at another clock is another frame: the pairing refuses it, never pairs it.
    drift = os.path.join(work, "drift.csv")
    if os.path.exists(drift):
        os.remove(drift)
    for arm, ppm in (("a", "0"), ("b", "200")):
        run = subprocess.run([tool, "--rung", "3", "--snr-db", SNRS[1], "--frames", "2", "--seed",
                              str(SEED), "--clock-ppm", ppm, "--outcomes", drift, "--tx-label", arm],
                             capture_output=True, text=True)
        if run.returncode != 0:
            fail(f"clock arm {arm}: exit {run.returncode}: {run.stderr}")
    with open(drift, newline="") as handle:
        keys = {r["tx"]: r["geometry"] for r in csv.DictReader(handle)}
    if keys != {"a": "robust", "b": "robust/ppm200"}:
        fail(f"clock keys {keys}")
    pair = subprocess.run([sys.executable, "-I", "-B", paired, "--arms", "a", "b", "--by", "tx",
                           drift], capture_output=True, text=True)
    if pair.returncode != 1 or "frames have no" not in pair.stderr:
        fail(f"paired_outcomes paired arms at two clocks (exit {pair.returncode}): {pair.stderr}")
    print("robust_fer outcomes: the rows' counts, seed + f, paired by tx")


if __name__ == "__main__":
    main()
