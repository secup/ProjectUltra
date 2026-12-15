"""Exercise the full tx -> channel -> rx -> rate replay with no truth-fed locks."""

import csv
import io
import math
import re
import subprocess
import sys


def invoke(*args, code=0):
    result = subprocess.run([sys.argv[1], *args], capture_output=True, text=True, check=False)
    assert result.returncode == code, (args, result.returncode, result.stderr)
    if code:
        assert "usage" in result.stderr and not result.stdout
    return result


def run(*args, code=0):
    return invoke(*args, code=code).stdout


def check(text, count, arms):
    rows = list(csv.DictReader(io.StringIO(text)))
    assert len(rows) == count * len(arms) * 13
    turn = int(rows[0]["turn_samples"])
    assert turn > 0
    indices = set()
    streams = {}
    for row in rows:
        b, r, i = (int(row[k]) for k in ("burst", "rung", "slot"))
        assert b in range(count) and r in arms and i in range(13)
        assert int(row["air_start"]) == b * turn and int(row["turn_samples"]) == turn
        digest = int(row["stream_digest"])
        assert 0 <= digest < 2**64 and streams.setdefault(b, digest) == digest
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
    assert len(set(streams.values())) == count
    return rows


def check_reads(path, level, descriptor):
    args = [*path, "--bursts", "1", "--snr-db", level, "--rung", "4"]
    free = invoke(*args, "--reads", "unrestricted")
    slow = invoke(*args, "--reads", "slowest")
    # Pin the station fixture in samples. A cost change requires a fresh study.
    identity = re.fullmatch(r"(seed=1071 rung=4 block_digest=\d+) reads=unrestricted\n",
                            free.stderr)
    assert identity and slow.stderr == (
        identity[1] + " reads=slowest decode_samples=18144 read_samples=18144 "
        "reread_samples=19152\n"
    )
    before, after = (check(result.stdout, 1, [4]) for result in (free, slow))
    assert all(row["anchor"] == row["reported"] == "1" and row["descriptor"] == descriptor
               for row in before + after)
    # No past history differs on the first burst. Earlier slots can still
    # re-read, even on fallback. Only the last place runs out of time.
    assert before[:-1] == after[:-1]
    assert any(row["reread_attempted"] == "1" for row in after[:-1])
    assert before[-1]["stream_digest"] == after[-1]["stream_digest"]
    assert before[-1]["reread_attempted"] == "1"
    assert after[-1]["reread_attempted"] == after[-1]["reread_accepted"] == "0"
    if descriptor == "0":
        assert all(row["service"] == row["valid"] == "0" for row in before + after)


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
    run(*clean, "--reads", "other", code=2)
    run(*clean, "--reads", "slowest", "--reads", "unrestricted", code=2)
    text = run(*clean)
    rows = check(text, 2, [4])
    assert all(r["valid"] == r["service"] == "1" for r in rows)
    assert any(float(r["p4"]) == 1 and float(r["z4"]) > 37 for r in rows)
    lost = check(run("--seed", "1071", "--bursts", "1", "--snr-db", "-60",
                     "--rung", "13"), 1, [13])
    assert all(r["anchor"] == r["valid"] == r["service"] == "0" for r in lost)
    assert lost[0]["turn_samples"] == rows[0]["turn_samples"]
    # Even when a fallback slot is reported, losing the descriptor rules
    # out both service and an evidence update. check() checks all p and z.
    path = ["--seed", "1071", "--fading", "poor", "--qsb", "3,60", "--dial-hz", "7.3"]
    check_reads(path, "-8", "0")
    check_reads(path, "0", "1")
    joint = [*path, "--bursts", "2", "--snr-db", "6"]
    isolated = check(run(*joint, "--rung", "4"), 2, [4])
    assert all(r["channel"] == "poor/qsb-3-60" and float(r["dial_hz"]) == 7.3 for r in isolated)
    assert isolated[0]["stream_digest"] != rows[0]["stream_digest"]
    all_rows = check(run(*joint), 2, range(4, 14))
    assert [r for r in all_rows if r["rung"] == "4"] == isolated


if __name__ == "__main__":
    main()
