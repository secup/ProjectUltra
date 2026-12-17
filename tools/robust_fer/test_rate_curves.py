#!/usr/bin/env python3
"""rate_curves.py on curves of known truth (docs/design/tools.md, Rate's decode curves): a curve
and an offset come back inside their intervals; a channel's frame count does not move a pooled
curve; a pair's shift is its channels' mean, AWGN's through the offsets; a curve read through its
shift predicts another where that shift is exact; a frame with a reading and no carrier SNR counts
at odds 0, as rate::decodeOdds reads it; a shift pools every curve of a modem, as rate keys
kCarrierShiftDb, and ROBUST_MODEMS names each robust rung's modem as robust_fer's rows do (the
catalog's), every OFDM rung its own; a shift missing a channel has no mean; frames pair only at one
dial; a line of another width is refused.

Usage: test_rate_curves.py ROBUST_FER WORK_DIR"""
import itertools
import math
import os
import subprocess
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, os.pardir, "sweep_common")]
import rate_curves as rc  # noqa: E402
from sweep_statistics import splitmix64  # noqa: E402


def synthetic(path, rung, seeds, shifts, x50s=None, dial="7.3"):
    """A curve of known truth on each channel of `shifts`: carrier SNR = SNR + its shift +
    N(0, 0.5), decoded with probability logistic(carrier; the channel's x50 in `x50s`, else 3,
    0.4), information = carrier / 20 + 0.1."""
    stream = splitmix64(rung)
    with open(path, "w", newline="") as file:
        file.write(",".join(rc.HEADER) + "\n")
        for (channel, offset), snr in itertools.product(shifts.items(), range(-6, 0)):
            for seed in range(seeds):
                u = [(next(stream) >> 11) / 2.0 ** 53 for _ in range(3)]
                carrier = snr + offset + 0.5 * math.sqrt(-2 * math.log(u[0] or 1e-300)) * math.cos(
                    2 * math.pi * u[1])
                decoded = u[2] < rc.at(((x50s or {}).get(channel, 3.0), 0.4), carrier)
                file.write(f"r,{rung},robust,{channel},none,{dial},0,0,0,none,sim,s,{snr},{seed},"
                           f"{int(decoded)},0,{carrier / 20 + 0.1:.5f},{carrier:.4f}\n")


def fitting(work):
    """A known curve and offset come back; a channel's frame count does not move a pooled curve."""
    one, three = os.path.join(work, "one.csv"), os.path.join(work, "three.csv")
    synthetic(one, 1, 400, {"awgn": 8.0, "poor": 8.0})
    fitted = rc.curves_of(rc.read([one])["1/s"])
    (_, _), (x_low, x_high), (w_low, w_high), _ = fitted["carrier"]
    mean, (low, high), _ = fitted["offset"]
    synthetic(three, 3, 400, {"awgn": 8.0, "good": 8.0}, {"good": 5.0})
    frames = rc.read([three])["3/s"]
    thinned = [f for f in frames if f.channel == "awgn" or f.seed < 100]
    pooled = [rc.logistic(f, lambda f: f.carrier, False)[0] for f in (frames, thinned)]
    return [(x_low <= 3.0 <= x_high and w_low <= 0.4 <= w_high, "the carrier curve"),
            (low <= 8.0 <= high and abs(mean - 8.0) < 0.1, "the offset"),
            (abs(fitted["information"][0][0] - 0.25) < 0.01, "the information curve"),
            (abs(pooled[0] - pooled[1]) < 0.15, "a uniform prior over the channels")]


def carrying(work):
    """Spread rungs 1 and 2 against DQPSK rung 3: the shifts, pooled by modem, and predictions."""
    paths = [os.path.join(work, f"carry_{r}.csv") for r in (1, 2, 3)]
    synthetic(paths[0], 1, 400, {"awgn": 8.0, "good": 8.0, "moderate": 8.0, "poor": 8.0})
    synthetic(paths[1], 2, 400, {"awgn": 8.0, "good": 6.0, "moderate": 6.0, "poor": 6.0})
    synthetic(paths[2], 3, 400, {"awgn": 6.0, "good": 5.0, "moderate": 5.0, "poor": 5.0})
    curves = rc.read(paths)
    fits = {n: rc.curves_of(f) for n, f in curves.items()}
    one, two, dqpsk = curves["1/s"], curves["2/s"], curves["3/s"]
    down, down_mean = rc.shift([one], [dqpsk])
    up, up_mean = rc.shift([dqpsk], [one])
    keyed = [rc.pair_shift(curves, a, b)[1] for a, b in (("1/s", "3/s"), ("2/s", "3/s"))]
    checks = [(abs(down["poor"][0] + 3.0) < 0.1 and abs(up["awgn"][0] - 2.0) < 0.1,
               "the channels' shifts"),
              (abs(down_mean + 2.75) < 0.1 and abs(up_mean - 2.75) < 0.1, "the pooled shifts"),
              (keyed[0] == keyed[1] == rc.shift([one, two], [dqpsk])[1] and
               abs(keyed[0] - down_mean) > 0.2, "one shift per modem, its curves pooled")]
    rows = [r for r in rc.predictions(curves, fits, "carrier", "1/s", "3/s", down["poor"][0])
            if r[0] == "poor"]
    seeds = sum(n for _, _, n, _, _ in rows)
    expected = sum(d for *_, d in rows) / seeds
    predicted = sum(p * n for _, _, n, p, _ in rows) / seeds
    checks.append((abs(predicted - expected) < 0.03, "a prediction through its shift"))
    blank = dict(curves, **{"1/s": [f._replace(carrier=None) if f.seed % 4 == 0 else f
                                    for f in one]})
    rows = rc.predictions(blank, fits, "carrier", "1/s", "3/s", down["poor"][0])
    read = [rc.odds(fits["3/s"], "carrier", f, down["poor"][0]) for f in blank["1/s"]]
    checks.append((sum(n for _, _, n, _, _ in rows) == len(one) and
                   abs(sum(p * n for _, _, n, p, _ in rows) - sum(read)) < 1e-9 and
                   read.count(0.0) == len(one) // 4, "a frame without a carrier SNR at odds 0"))
    return checks


def modems(robust_fer, work):
    """ROBUST_MODEMS against robust_fer's rows: each rung's modem as the catalog names it; every
    OFDM rung its own modem."""
    run = subprocess.run([robust_fer, "--rung", ",".join(rc.ROBUST_MODEMS), "--snr-db", "10",
                          "--frames",
                          "1", "--jobs", "1"], capture_output=True, text=True, cwd=work)
    named = {}
    for line in run.stdout.splitlines():
        cells = line.split("|")
        if len(cells) > 2 and cells[1].strip()[:1].isdigit():
            rung, name = cells[1].split()[:2]
            named[rung] = name
    ofdm = [rc.modem(f"{r}/s")[0] for r in range(4, 14)]
    return [(run.returncode == 0 and named == rc.ROBUST_MODEMS,
             f"ROBUST_MODEMS as robust_fer names {named}"),
            (len(set(ofdm)) == 10 and not set(ofdm) & set(rc.ROBUST_MODEMS.values()),
             "every OFDM rung its own modem")]


def covering(work):
    """A shift missing a fading channel has no mean, and frames at another dial do not pair."""
    paths = [os.path.join(work, f"cover_{r}.csv") for r in (1, 3)]
    synthetic(paths[0], 1, 200, {"awgn": 8.0, "poor": 8.0})
    synthetic(paths[1], 3, 200, {"awgn": 6.0, "good": 5.0, "moderate": 5.0, "poor": 5.0})
    curves = rc.read(paths)
    channels, mean = rc.shift([curves["1/s"]], [curves["3/s"]])
    other = os.path.join(work, "cover_dial.csv")
    synthetic(other, 1, 200, {"awgn": 8.0, "good": 8.0, "moderate": 8.0, "poor": 8.0},
              dial="5.0")
    apart = rc.shift([rc.read([other])["1/s"]], [curves["3/s"]])
    return [(mean is None and set(channels) == {"awgn", "poor"}, "a channel missing, no mean"),
            (apart is not None and set(apart[0]) == {"awgn"} and apart[1] is None,
             "frames at another dial do not pair")]


def refusing(work):
    one = os.path.join(work, "one.csv")
    with open(one, "a") as file:
        file.write("r,1,robust,awgn\n")
    try:
        rc.read([one])
        return [(False, "a short line is refused")]
    except rc.Refused:
        return []


def main():
    robust_fer, work = (os.path.abspath(a) for a in sys.argv[1:3])
    os.makedirs(work, exist_ok=True)
    checks = (fitting(work) + carrying(work) + modems(robust_fer, work) + covering(work) +
              refusing(work))
    failed = [what for ok, what in checks if not ok]
    print("rate_curves: " + ("failed: " + ", ".join(failed) if failed else "passed"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
