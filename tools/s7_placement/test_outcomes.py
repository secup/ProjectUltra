"""A clean synthetic W2 recording, including the early negative control."""

import csv
import subprocess
import sys
import tempfile
from pathlib import Path

ENDS = [0, 24, 25, 48, 72, 96, 36480, -115]


def check(condition, message):
    if not condition:
        raise AssertionError(message)


def run(tool, file, **changes):
    options = dict(geometry="wide", order="down-up", tx_clip="station", members=2,
                   rung=4, snr_db=40, dial_hz=7.3, clock_ppm=0, prior_error_hz=4,
                   tap_set="single", window_starts=72961, end_offsets=",".join(map(str, ENDS)),
                   seed=1, histories=1, outcomes=file)
    options.update(changes)
    args = [tool]
    for key, value in options.items():
        args.extend(["--" + key.replace("_", "-"), str(value)])
    return subprocess.run(args, capture_output=True, text=True)


def check_row(row, offset):
    check(int(row["to"]) - int(row["from"]) == 72960, "window width")
    check(int(row["to"]) - int(row["first"]) == offset, "input-clock end")
    positive = offset >= 0
    for slot in ("header", "data0", "data1"):
        for field in ("seen", "exact"):
            check(int(row[f"{slot}_{field}"]) == positive, slot)
    check(all(row[c] == "0" for c in ("wrong", "spurious", "duplicates")), "false event")
    check(int(row["pair_reads"]) == positive, "pair attribution")
    check(int(row["reads"]) == positive, "descriptor read count")
    if positive:
        first = row["candidate_trace"].split("|")[0].split(":")
        check(len(first) == 6 and first[-1] == "1", "attempt trace")
        check(len(row["event_trace"].split("|")) == 3, "one event per slot")
    else:
        check(not row["event_trace"], "control event")


def main(tool):
    with tempfile.TemporaryDirectory() as directory:
        file = Path(directory) / "placement.csv"
        for bad in (dict(end_offsets="0,24"), dict(window_starts=72960),
                    dict(seed=2**64 - 1, histories=2), dict(histories=0), dict(tap_set="other")):
            check(run(tool, file, **bad).returncode == 2 and not file.exists(), str(bad))
        result = run(tool, file)
        check(result.returncode == 0, result.stderr)
        check("W2 passes 8" in result.stdout, result.stdout)
        with file.open(encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        check([int(row["end_offset"]) for row in rows] == ENDS, "missing or repeated end")
        check(len({(r["first"], r["audio_crc"], r["seed"]) for r in rows}) == 1, "unpaired")
        for row, offset in zip(rows, ENDS):
            check_row(row, offset)


if __name__ == "__main__":
    main(sys.argv[1])
