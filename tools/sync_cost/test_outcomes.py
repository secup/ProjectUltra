"""The sync_cost measurement record, including append failures and exact seed ordering."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile


def run(path, levels, frames, seed, expected):
    command = [sys.argv[1], "--rung", "5", "--snr-db", levels, "--geometry", "wide",
               "--order", "down-up", "--fading", "awgn", "--tx-clip", "2.1,4",
               "--frames", str(frames), "--seed", str(seed), "--outcomes", str(path)]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != expected:
        raise AssertionError((result.returncode, result.stdout, result.stderr))
    return result.stdout


def check_records(path):
    seed = (1 << 32) - 1
    run(path, "42,40", 2, seed, 0)
    prefix = path.read_bytes()
    run(path, "44", 1, (1 << 64) - 1, 0)
    data = path.read_bytes()
    assert data.startswith(prefix) and b"\r" not in data and data.endswith(b"\n")
    with path.open(newline="") as file:
        rows = list(csv.DictReader(file))
    assert [(int(row["snr_db"]), int(row["seed"])) for row in rows] == [
        (40, seed), (40, seed + 1), (42, seed), (42, seed + 1), (44, (1 << 64) - 1)]
    for row in rows:
        assert row["geometry"] == "wide/cp128" and row["order"] == "down-up"
        assert row["advance"] == "24"
        assert row["clip_ratio"] == "2.1" and row["passes"] == "4"
        assert row["acquired"] == row["handed"] == "success"
        assert row["acquired_wrong_order"] == row["handed_wrong_order"] == "0"
        assert row["acquired_attempts"] == row["handed_attempts"] == "1"
        companions = int(row["companions"])
        assert int(row["false_events"]) == companions + int(row["other_events"])
        assert int(row["wrong_order_in_cp"]) == 0
        for tag in ("reversed", "one_early", "one_late", "offset_33_43_hz"):
            assert 0 <= int(row[tag]) <= companions
    # A new noise level on the same sent data must move its Es/N0 by exactly that offset.
    for lo, hi in zip(rows[:2], rows[2:4]):
        change = float(hi["data_es_n0_db"]) - float(lo["data_es_n0_db"])
        assert math.isclose(change, 2.0, rel_tol=1e-12)
    return prefix


with tempfile.TemporaryDirectory() as directory:
    target = Path(directory) / "paired.csv"
    original = check_records(target)
    for malformed in (b"old,header\n", original.replace(b"\n", b"\r\n"), original[:-1]):
        target.write_bytes(malformed)
        assert run(target, "40", 1, 1, 1) == ""
        assert target.read_bytes() == malformed
