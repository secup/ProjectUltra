"""Compare two receiver builds with commands off, candidate minus baseline.

Run compare_receivers.py BASELINE_DIR CANDIDATE_DIR NEW_DIR. Use transfer_sweep
--arm hold on both builds with the same radio plan and >=8 seeds per cell.
The unit of pairing and resampling is the entire call. A file refused as
corrupt counts once regardless of cause. An exact file without confirmation
still costs the whole call and contributes zero delivered bits.
"""

import csv
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import check_cell
from paired_calls import SETTINGS, estimate, indices, interval, load, outcome, require, write


def verified(root):
    cells = load(root, "hold")
    for index, row, calls in cells.values():
        require(row["policy"] == "no_receiver_commands", "receiver commands enabled")
        require(len(calls) >= 8, "receiver comparison needs at least eight paired seeds")
        require("corrupt_files" in row, "missing file integrity data")
        check_cell(root, index, row, [calls[k] for k in sorted(calls)])
    return cells


def pooled_delta(left, right):
    # Resample the two sums in each ratio with the very same seed indices.
    # A slow failed call changes the denominator even when its rate is zero.
    def totals(calls):
        return ([8 * int(c["delivered_bytes"]) for c in calls],
                [float(c["elapsed_s"]) for c in calls])

    def rate(arm, draw):
        bits, elapsed = arm
        return sum(map(bits.__getitem__, draw)) / sum(map(elapsed.__getitem__, draw))

    a, b = totals(left), totals(right)
    n = len(left)
    delta = rate(b, range(n)) - rate(a, range(n))
    bounds = interval(rate(b, draw) - rate(a, draw) for draw in indices(n))
    return delta, *bounds


def compare(baseline, candidate):
    require(not baseline.samefile(candidate), "expected two report directories")
    left, right = verified(baseline), verified(candidate)
    require(left.keys() == right.keys(), "different SNRs")
    pairs, summaries = [], []
    for snr, (_, a, calls_a) in left.items():
        _, b, calls_b = right[snr]
        for key in SETTINGS:
            require(a[key] == b[key], f"different {key} at {snr} dB")
        require(calls_a.keys() == calls_b.keys(), "unmatched seeds")
        seeds = sorted(calls_a)
        rates, elapsed = [], []
        for seed in seeds:
            ca, cb = calls_a[seed], calls_b[seed]
            rate_a, time_a, size_a = outcome(ca)
            rate_b, time_b, size_b = outcome(cb)
            rates.append(rate_b - rate_a)
            elapsed.append(time_b - time_a)
            pairs.append((snr, seed, ca["file_verdict"], cb["file_verdict"],
                          size_a, size_b, time_a, time_b, rates[-1], elapsed[-1]))
        pooled = pooled_delta([calls_a[k] for k in seeds], [calls_b[k] for k in seeds])
        summaries.append((snr, *(a[k] for k in SETTINGS),
                          *(row[k] for row in (a, b) for k in METRICS),
                          *pooled, *estimate(rates), *estimate(elapsed)))
    return pairs, summaries


METRICS = ("pooled_bps", "failures", "failed_s", "corrupt_files")


def report(baseline, candidate, out):
    pairs, summaries = compare(baseline, candidate)
    out.mkdir()
    write(out / "pairs.csv",
          ("snr_db", "seed", "baseline_verdict", "candidate_verdict",
           "baseline_delivered_bytes", "candidate_delivered_bytes", "baseline_elapsed_s",
           "candidate_elapsed_s", "delta_bps", "delta_elapsed_s"), pairs)
    write(out / "summary.csv",
          ("snr_db", *SETTINGS, *(f"{arm}_{k}" for arm in ("baseline", "candidate")
                                 for k in METRICS),
           "pooled_delta_bps", "pooled_low95", "pooled_high95", "mean_delta_bps",
           "bps_low95", "bps_high95", "mean_delta_elapsed_s", "elapsed_low95_s",
           "elapsed_high95_s"), summaries)


if __name__ == "__main__":
    if len(sys.argv) != 4:
        sys.exit("usage: compare_receivers.py BASELINE_DIR CANDIDATE_DIR NEW_DIR")
    try:
        report(*(Path(arg) for arg in sys.argv[1:]))
    except (OSError, KeyError, TypeError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"compare_receivers: {error}")
