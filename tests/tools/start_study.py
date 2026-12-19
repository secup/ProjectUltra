"""Compare automatic and robust first rungs on identical wideband sweep inputs."""

from collections import Counter
import csv
import math
from pathlib import Path
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import check_totals  # noqa: E402
from first_air import opening  # noqa: E402
from paired_calls import audit_status, estimate, load, match, require, write  # noqa: E402
from window_study import SAMPLE_RATE, TIMEOUT_S, check_evidence  # noqa: E402


# One directory per invocation. A station can fail to connect, connect without a
# completed burst, or put at least one complete DATA burst on the air.
OUTCOMES = ("no_connection", "no_data", "miss", "accepted")
SETTINGS = ("channel", "snr_db", "file_bytes", "caller_short", "callee_short", "first_seed",
            "seeds", "initial_rung", "shannon_bps", "raw_bps")


def verify(cell, automatic):
    index, row, calls = cell
    expected = dict(direction="ab", trace="station_only", policy="provisional", geometry="wide",
                    level_ab="none", level_ba="none", keying="ptt", ofdm_window="13",
                    timeout_samples=str(TIMEOUT_S * SAMPLE_RATE))
    for key, value in expected.items():
        require(row[key] == value, f"wrong {key} at cell {index}")
    require(row["channel"] in ("awgn", "good", "moderate", "poor") and
            -12 <= float(row["snr_db"]) == float(row["snr_ba_db"]) <= 25 and
            float(row["dial_hz"]) == float(row["clock_ppm"]) == 0 and
            float(row["peak"]) == 0.5 and float(row["occupied_hz"]) == 2765.625,
            f"unexpected radio settings at cell {index}")
    if automatic:
        require(row["initial_rung"] == "auto", "expected automatic start")
    else:
        require(row["initial_rung"] in ("1", "2", "3") and 0 < float(row["raw_bps"]) < math.inf,
                "expected fixed robust start and raw rate")
    require(0 < float(row["shannon_bps"]) < math.inf, "invalid channel ceiling")
    for call in calls.values():
        require("item_bytes" in call.record and "transfer_s" in call.record and
                "short_done" in call.record and "first_sent_rung" in call.record and
                call.elapsed_s <= TIMEOUT_S, "missing layout, start or timing evidence")
        require((not call.pick or call.pick <= 13) and
                all(int(entry.split("=")[0]) <= 13 for entry in call.record["sent_rungs"].split()),
                "unknown wideband rung")
    durations = [c.elapsed_s for c in calls.values()]
    require(audit_status(row, durations) == "clean", "missing air audit")
    check_totals(row, [c.record for c in calls.values()], math.fsum(durations))


def collect(root, automatic):
    cells = load(root, "commands")
    files = {"summary.csv", "calls.csv"}
    for cell in cells.values():
        verify(cell, automatic)
        index, _, calls = cell
        for seed in calls:
            files.update((f"{index}-{seed}.csv", f"timeline-{index}-{seed}.csv"))
        check_evidence(root, cell)
    require({p.name for p in root.glob("*.csv")} == files, f"unexpected tables in {root}")
    return cells


def observation(root, index, seed, call):
    accepted = opening(root / f"timeline-{index}-{seed}.csv", call)
    if accepted is None:
        outcome = "no_data" if call.record["connect_s"] else "no_connection"
    else:
        outcome = "accepted" if accepted else "miss"
    delivered = int(call.record["delivered_bytes"]) > 0
    return dict(first=call.record["first_sent_rung"], outcome=outcome,
                fallback=int(call.record["fallback"]), delivered=int(delivered),
                elapsed_s=call.elapsed_s, charged_s=call.elapsed_s if delivered else TIMEOUT_S,
                bps=call.rate)


def paired(left, right, roots):
    _, pairs = match(left, right, varying="initial_rung")
    for seed, x, y in pairs:
        a = observation(roots[0], left[0], seed, x)
        b = observation(roots[1], right[0], seed, y)
        yield dict(seed=seed, **{"fixed_" + k: v for k, v in a.items()},
                   **{"auto_" + k: v for k, v in b.items()},
                   delta_bps=b["bps"] - a["bps"], delta_charged_s=b["charged_s"] - a["charged_s"])


def summarize(pairs):
    result = {}
    for side in ("fixed_", "auto_"):
        counts = Counter(p[side + "outcome"] for p in pairs)
        for category in OUTCOMES:
            result[side + category] = counts[category]
        for count in ("delivered", "fallback"):
            result[side + count] = sum(p[side + count] for p in pairs)
    for difference, field in ((-1, "lost_seeds"), (1, "gained_seeds")):
        result[field] = " ".join(str(p["seed"]) for p in pairs
                                 if p["auto_delivered"] - p["fixed_delivered"] == difference)
    for field in ("delta_bps", "delta_charged_s"):
        values = estimate([p[field] for p in pairs])
        for prefix, value in zip(("mean_", "low95_", "high95_"), values):
            result[prefix + field] = value
    return result


def report(fixed, auto, out):
    left, right = collect(fixed, False), collect(auto, True)
    require(left.keys() == right.keys(), "different cells")
    records, summaries = [], []
    for key in sorted(left):
        settings = {k: left[key][1][k] for k in SETTINGS}
        pairs = list(paired(left[key], right[key], (fixed, auto)))
        records.extend({**settings, **pair} for pair in pairs)
        summaries.append({**settings, **summarize(pairs)})
    out.mkdir()
    for name, table in (("pairs", records), ("summary", summaries)):
        write(out / (name + ".csv"), table[0].keys(), (row.values() for row in table))


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: start_study.py ROBUST_DIRECTORY AUTO_DIRECTORY NEW_DIRECTORY")
    try:
        report(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"start_study: {error}")
