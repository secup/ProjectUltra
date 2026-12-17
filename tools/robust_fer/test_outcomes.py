#!/usr/bin/env python3
"""robust_fer --outcomes against its own rows: two arms on the same seeds (DQPSK R1/4 on AWGN at a
point between none and all decoded, and a point that decodes all), each point's lines in the file
counting what its row prints, frame f at seed + f, each decoded frame with its reading (bit
information in [0, 1], a carrier SNR that follows the channel's: 7 dB more at 3 dB than at -4
dB, within 1, and its chirp's channel SNR, the same and within 1 dB of the channel's), and
tools/ofdm_fer/paired_outcomes.py pairing the two arms frame by frame; two arms
at different card clocks are two settings, never paired.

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


def check_readings(rows):
    """Every decoded frame has its reading, in range; the carrier SNR and the chirp's channel SNR
    follow the channel's, the chirp's within 1 dB of it."""
    readings = {k: {snr: [] for snr in SNRS} for k in ("carrier_snr_db", "chirp_snr_db")}
    for r in rows:
        if r["decoded"] == "1" and "" in (r["bit_information"], r["carrier_snr_db"],
                                          r["chirp_snr_db"]):
            fail(f"a decoded frame without its reading: {r}")
        if r["bit_information"] and not 0.0 <= float(r["bit_information"]) <= 1.0:
            fail(f"bit information {r['bit_information']} outside [0, 1]")
        for k, by_snr in readings.items():
            if r[k]:
                by_snr[r["snr_db"]].append(float(r[k]))
    for k, by_snr in readings.items():
        low, high = (sum(c) / len(c) for c in (by_snr[SNRS[0]], by_snr[SNRS[1]]))
        if abs(high - low - 7.0) > 1.0:
            fail(f"{k} {low:.2f} dB at {SNRS[0]} dB and {high:.2f} at {SNRS[1]}: not 7 dB apart")
    chirp = readings["chirp_snr_db"]
    if any(abs(sum(chirp[s]) / len(chirp[s]) - float(s)) > 1.0 for s in SNRS):
        fail(f"the chirp's channel SNR off its channel's: {chirp}")


def check_seal(rows, paired, work):
    """Same seed, different seal: neither a pair nor a common setting for one curve."""
    row = rows[0]
    if row["geometry"] != "robust/callee":
        fail(f"missing callee setting: {row['geometry']}")
    path = os.path.join(work, "seals.csv")
    old = dict(row, geometry="robust")
    with open(path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=row.keys())
        writer.writeheader()
        writer.writerows([dict(row, tx="a"), dict(old, tx="b")])
    pair = subprocess.run([sys.executable, "-I", "-B", paired, "--arms", "a", "b", "--by", "tx",
                           path], capture_output=True, text=True)
    if pair.returncode != 1 or "frames have no" not in pair.stderr:
        fail(f"paired_outcomes did not separate the two seals: {pair.stderr}")
    with open(path, "a", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=row.keys())
        writer.writerow(dict(old, tx="a", seed=str(int(row["seed"]) + 1)))
    curves = os.path.join(os.path.dirname(__file__), "rate_curves.py")
    fit = subprocess.run([sys.executable, "-I", "-B", curves, "fit", path],
                         capture_output=True, text=True)
    if fit.returncode != 1 or "robust/callee" not in fit.stderr or "'robust'" not in fit.stderr:
        fail(f"rate_curves did not separate the two seals: {fit.stderr}")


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
    check_readings(rows)
    check_seal(rows, paired, work)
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
    if keys != {"a": "robust/callee", "b": "robust/callee/ppm200"}:
        fail(f"clock keys {keys}")
    pair = subprocess.run([sys.executable, "-I", "-B", paired, "--arms", "a", "b", "--by", "tx",
                           drift], capture_output=True, text=True)
    if pair.returncode != 1 or "frames have no" not in pair.stderr:
        fail(f"paired_outcomes paired arms at two clocks (exit {pair.returncode}): {pair.stderr}")
    print("robust_fer outcomes: the rows' counts, seed + f, paired by tx")


if __name__ == "__main__":
    main()
