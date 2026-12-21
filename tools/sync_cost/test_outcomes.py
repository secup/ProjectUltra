"""The sync_cost measurement record, including append failures and exact seed ordering."""
import csv
import math
from pathlib import Path
import subprocess
import sys
import tempfile


def run(path, levels, frames, seed, expected, *options):
    command = [sys.argv[1], "--rung", "5", "--snr-db", levels, "--geometry", "wide",
               "--order", "down-up", "--fading", "awgn", "--tx-clip", "2.1,4",
               "--frames", str(frames), "--seed", str(seed), "--outcomes", str(path), *options]
    result = subprocess.run(command, capture_output=True, text=True, check=False)
    if result.returncode != expected:
        raise AssertionError((result.returncode, result.stdout, result.stderr))
    return result.stdout


def check_records(path):
    seed = (1 << 32) - 1
    short = run(path, "42,40", 2, seed, 0)
    assert "Acquisition floor unjudged (48 dB PEP missing)" in short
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
        assert row["final_limit"] == "0"
        assert row["acquire"] == row["place"] == "chirp" and row["prior_error_hz"] == "0"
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
    floor_path = Path(directory) / "floor.csv"
    last = (1 << 64) - 1
    report = run(floor_path, "49,48,47", 2, last - 1, 0)
    assert "50% FER" in report
    assert f"Acquisition floor at 48 dB PEP, seeds {last - 1} through {last}" in report
    assert "handed errors 0, handed-only wins 0/2" in report
    assert "one-sided 95% upper 77.639320%. 2% budget unjudged (too few frames)" in report
    with floor_path.open(newline="") as file:
        records = list(csv.DictReader(file))
    assert [int(row["snr_db"]) for row in records] == [47, 47, 48, 48, 49, 49]
    assert all(row["acquired"] == row["handed"] == "success" for row in records)
    target = Path(directory) / "paired.csv"
    original = check_records(target)
    for malformed in (b"old,header\n", original.replace(b"\n", b"\r\n"), original[:-1]):
        target.write_bytes(malformed)
        assert run(target, "40", 1, 1, 1) == ""
        assert target.read_bytes() == malformed
    # Paired arms share one file whichever ran first, told apart by their columns. The noise
    # exposure is the arm's own chirp's.
    arms = {("short-chirp", place): ("--acquire", "short-chirp", "--place", place)
            for place in ("chirp", "lts")}
    for order in (list(arms), list(arms)[::-1]):
        pair = Path(directory) / f"{order[0][1]}-first.csv"
        for arm in order:
            report = run(pair, "40", 1, 7, 0, "--noise-seconds", "2", *arms[arm])
            assert "Noise only, a 0.378 s chirp" in report
        with pair.open(newline="") as file:
            assert [(row["acquire"], row["place"]) for row in csv.DictReader(file)] == order
    full = run(Path(directory) / "full.csv", "40", 1, 7, 0, "--noise-seconds", "2")
    assert "Noise only, a 1.200 s chirp" in full
