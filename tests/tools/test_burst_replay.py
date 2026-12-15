"""Exercise the full tx -> channel -> rx -> rate replay with no truth-fed locks."""

import csv
import io
import math
import subprocess
import sys


def run(*args, code=0):
    result = subprocess.run([sys.argv[1], *args], capture_output=True, text=True, check=False)
    assert result.returncode == code, (args, result.returncode, result.stderr)
    if code:
        assert "usage" in result.stderr and not result.stdout
    return result.stdout


def check(text, count, arms):
    rows = list(csv.DictReader(io.StringIO(text)))
    assert len(rows) == count * len(arms) * 13
    turn = int(rows[0]["turn_samples"])
    assert turn > 0
    indices = set()
    for row in rows:
        b, r, i = (int(row[k]) for k in ("burst", "rung", "slot"))
        assert b in range(count) and r in arms and i in range(13)
        assert int(row["air_start"]) == b * turn and int(row["turn_samples"]) == turn
        assert int(row["payload_bytes"]) > 0 and int(row["slots"]) == 13
        indices.add((b, r, i))
        anchor, desc, accepted, service, valid = (
            int(row[k]) for k in ("anchor", "descriptor", "accepted", "service", "valid")
        )
        assert desc <= anchor and valid <= desc
        assert service == desc * accepted
        assert int(row["reread_accepted"]) <= min(accepted, int(row["reread_attempted"]))
        assert row["read_rung"] == (str(r) if row["reported"] == "1" else "")
        for target in range(4, 14):
            p = row[f"p{target}"]
            z = row[f"z{target}"]
            assert bool(p) == bool(z) == bool(valid)
            if valid:
                assert 0 <= float(p) <= 1 and math.isfinite(float(row[f"i{target}"]))
                assert math.isfinite(float(z))
                assert math.isclose(float(p), 1 / (1 + math.exp(-float(z))), rel_tol=1e-14)
    assert len(indices) == len(rows)
    return rows


def main():
    for seed in ("54201", "55000", "55400", "-1", "18446744073709551616"):
        run("--seed", seed, "--bursts", "1", "--snr-db", "10", code=2)
    common = ["--seed", "1071", "--snr-db", "25"]
    for bursts in ("0", "1.5", "18446744073709551615"):
        run(*common, "--bursts", bursts, code=2)
    run(*common, "--bursts", "1", "--qsb", "3,0", code=2)
    for rung in ("0", "3", "14", "260"):
        run(*common, "--bursts", "1", "--rung", rung, code=2)
    clean = [*common, "--bursts", "2", "--rung", "4"]
    text = run(*clean)
    rows = check(text, 2, [4])
    assert all(r["valid"] == r["service"] == "1" for r in rows)
    assert any(float(r["p4"]) == 1 and float(r["z4"]) > 37 for r in rows)
    lost = check(run("--seed", "1071", "--bursts", "1", "--snr-db", "-60",
                     "--rung", "13"), 1, [13])
    assert all(r["anchor"] == r["valid"] == r["service"] == "0" for r in lost)
    assert lost[0]["turn_samples"] == rows[0]["turn_samples"]
    if "--full" in sys.argv[2:]:
        # A separate worker for one rung must produce exactly the same rows.
        all_rows = check(run(*clean[:-2]), 2, range(4, 14))
        assert [r for r in all_rows if r["rung"] == "4"] == rows


if __name__ == "__main__":
    main()
