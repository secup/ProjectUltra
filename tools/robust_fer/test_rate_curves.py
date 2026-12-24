#!/usr/bin/env python3
"""rate_curves.py on curves of known truth (docs/design/tools.md, Rate's decode curves): a curve
and an offset come back inside their intervals; a channel's frame count does not move a pooled
curve; a pair's shift is its channels' mean, each read where the target
decides; a curve read through its
shift predicts another where that shift is exact; a frame with a reading and no carrier SNR counts
at odds 0, as rate::decodeOdds reads it, unless it is an OFDM member (its LTS read none: no vote,
as rate's OFDM controller counts it); a shift pools every curve of a modem, as rate keys
kCarrierShiftDb, and ROBUST_MODEMS names each robust rung's modem as robust_fer's rows do (the
catalog's), every OFDM rung its own; a shift missing a channel has no mean; a channel where the
target never decides (OFDM 13 failing every Poor frame) is named missing and withholds the shift
and the prediction, while one deciding on every channel is the four channels' plain mean;
frames pair only at one dial; a channel whose decodes are separable shows no curve of its own and leaves the pooled one; a
curve much steeper than the readings' spread is found, where full Newton steps overshoot; a
chirp's reading carries onto a carrier scale through its own shift and predicts there, a frame
without one left out; a file of the header before the chirp reads it as none, one with the
readings out of order is refused; a line of another width is refused. Predictions match each
curve to its own fit setting, refuse an empty comparison and show gaps in the common fit grid.

Usage: test_rate_curves.py ROBUST_FER WORK_DIR"""
import contextlib
import io
import itertools
import math
import os
import subprocess
import sys

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path[:0] = [HERE, os.path.join(HERE, os.pardir, "sweep_common")]
import rate_curves as rc  # noqa: E402
from curve_inputs import Frame  # noqa: E402
from sweep_statistics import splitmix64  # noqa: E402


def synthetic(path, rung, seeds, shifts, x50s=None, dial="7.3", readings=3):
    """A curve of known truth on each channel of `shifts`: carrier SNR = SNR + its shift +
    N(0, 0.5), decoded with probability logistic(carrier; the channel's x50 in `x50s`, else 3,
    0.4), information = carrier / 20 + 0.1, the chirp's channel SNR = SNR + N(0, 0.5) (the
    carrier's draw mirrored); the first `readings` of the readings."""
    stream = splitmix64(rung)
    with open(path, "w", newline="") as file:
        file.write(",".join(rc.HEADER + rc.READINGS[:readings]) + "\n")
        for (channel, offset), snr in itertools.product(shifts.items(), range(-6, 0)):
            for seed in range(seeds):
                u = [(next(stream) >> 11) / 2.0 ** 53 for _ in range(3)]
                radius = 0.5 * math.sqrt(-2 * math.log(u[0] or 1e-300))
                carrier = snr + offset + radius * math.cos(2 * math.pi * u[1])
                chirp = snr + radius * math.sin(2 * math.pi * u[1])
                decoded = u[2] < rc.at(((x50s or {}).get(channel, 3.0), 0.4), carrier)
                values = [f"{carrier / 20 + 0.1:.5f}", f"{carrier:.4f}", f"{chirp:.4f}"]
                file.write(f"r,{rung},robust,{channel},none,{dial},0,0,0,none,sim,s,{snr},{seed},"
                           f"{int(decoded)},0," + ",".join(values[:readings]) + "\n")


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
    one, two, dqpsk = curves["1/s"], curves["2/s"], curves["3/s"]
    to_dqpsk = rc.target_curve(dqpsk, "carrier")
    down, down_mean = rc.shift([one], [dqpsk])
    up, up_mean = rc.shift([dqpsk], [one])
    keyed = [rc.pair_shift(curves, a, b)[1] for a, b in (("1/s", "3/s"), ("2/s", "3/s"))]
    checks = [(abs(down["poor"][0] + 3.0) < 0.1 and abs(up["awgn"][0] - 2.0) < 0.1,
               "the channels' shifts"),
              (abs(down_mean + 2.75) < 0.1 and abs(up_mean - 2.75) < 0.1, "the pooled shifts"),
              (keyed[0] == keyed[1] == rc.shift([one, two], [dqpsk])[1] and
               abs(keyed[0] - down_mean) > 0.2, "one shift per modem, its curves pooled")]
    rows = [r for r in rc.predictions(curves, to_dqpsk, "carrier", "1/s", "3/s", down["poor"][0])
            if r[0] == "poor"]
    seeds = sum(n for _, _, n, _, _ in rows)
    expected = sum(d for *_, d in rows) / seeds
    predicted = sum(p * n for _, _, n, p, _ in rows) / seeds
    checks.append((abs(predicted - expected) < 0.03, "a prediction through its shift"))
    blank = dict(curves, **{"1/s": [f._replace(carrier=None) if f.seed % 4 == 0 else f
                                    for f in one]})
    rows = rc.predictions(blank, to_dqpsk, "carrier", "1/s", "3/s", down["poor"][0])
    read = [rc.odds(to_dqpsk, "carrier", f, down["poor"][0]) for f in blank["1/s"]]
    checks.append((sum(n for _, _, n, _, _ in rows) == len(one) and
                   abs(sum(p * n for _, _, n, p, _ in rows) - sum(read)) < 1e-9 and
                   read.count(0.0) == len(one) // 4, "a frame without a carrier SNR at odds 0"))
    member = dict(blank, **{"4/s": blank["1/s"]})
    rows = rc.predictions(member, to_dqpsk, "carrier", "4/s", "3/s", down["poor"][0])
    voting = [p for p, f in zip(read, blank["1/s"]) if f.carrier is not None]
    unread = next(f for f in blank["1/s"] if f.carrier is None)
    checks.append((sum(n for _, _, n, _, _ in rows) == len(voting) == len(one) - len(one) // 4 and
                   abs(sum(p * n for _, _, n, p, _ in rows) - sum(voting)) < 1e-9 and
                   rc.odds(to_dqpsk, "carrier", unread, 0.0, True) is None,
                   "an OFDM member without a carrier SNR: no vote"))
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
            (apart is None, "frames at another dial do not pair")]


def saturating():
    """AWGN's shift is read where the target decides: a source whose reading stops at 10 dB above
    where a target decodes from -2 dB on gives the shift it has there; a target that never decides
    gives none."""
    def frames(carrier_of, decoded_from):
        return [Frame("awgn", float(snr), seed, snr >= decoded_from, 0.5,
                      float(carrier_of(snr)), "7.3", None)
                for snr in range(-10, 31, 2) for seed in range(3)]
    source = frames(lambda snr: min(snr + 17.0, 10.0), -20)
    channels, _ = rc.shift([source], [frames(lambda snr: snr + 6.0, -8)])
    return [(abs(channels["awgn"][0] + 11.0) < 1e-9, "AWGN's shift where the target decides"),
            (rc.shift([source], [frames(lambda snr: snr + 6.0, -20)]) is None,
             "a target that never fails gives no shift")]


def separating(work):
    """AWGN decoding exactly above 3 dB carrier SNR (separable), Good on a logistic curve: the
    pooled curve is fitted, AWGN's own is None."""
    path = os.path.join(work, "steps.csv")
    synthetic(path, 2, 200, {"good": 8.0})
    frames = rc.read([path])["2/s"]
    steps = [f._replace(channel="awgn", decoded=f.carrier > 3.0) for f in frames]
    fitted = rc.curves_of(frames + steps)
    return [(fitted["per_channel"]["carrier"]["awgn"] is None and
             fitted["per_channel"]["carrier"]["good"] is not None and
             2.0 < fitted["carrier"][0][0] < 4.0, "a separable channel leaves the pooled curve")]


def steep():
    """A curve of width 0.024 at 0.1, each reading weighted by its true shares: three in ten spread
    over 0 to 1, the rest at 1. The likelihood's maximum is the curve itself."""
    readings = [(i / 200.0, 3.0) for i in range(201)] + [(1.0, 7.0 * 201)]
    total = sum(w for _, w in readings)
    mean = sum(x * w for x, w in readings) / total
    scale = math.sqrt(sum(w * (x - mean) ** 2 for x, w in readings) / total)
    points = []
    for x, w in readings:
        share = 1.0 / (1.0 + math.exp(-(x - 0.1) / 0.024))
        points += [((x - mean) / scale, 1.0, w * share), ((x - mean) / scale, 0.0, w * (1.0 - share))]
    fit = rc.newton(points)
    return [(fit is not None and abs(mean - fit[0] * scale / fit[1] - 0.1) < 1e-6 and
             abs(scale / fit[1] - 0.024) < 1e-6, "a steep curve is found"),
            (rc.newton([(z / 10.0, float(z > 3), 1.0) for z in range(-20, 20)]) is None,
             "separable decodes have no curve")]


def deciding(work):
    """Spread, DQPSK and OFDM 4 and 13 on every channel, OFDM 13 failing every Poor frame: spread
    to 13 names Poor missing, prints no mean and predicts nothing; spread to 4 is the plain mean of
    its four channels."""
    every = {"awgn": 6.0, "good": 5.0, "moderate": 5.0, "poor": 5.0}
    paths = {r: os.path.join(work, f"decide_{r}.csv") for r in (2, 3, 4, 13)}
    for r in (2, 3, 4):
        synthetic(paths[r], r, 200, every)
    synthetic(paths[13], 13, 200, every, {"poor": 100.0})
    curves = rc.read(list(paths.values()))
    channels, mean = rc.shift([curves["2/s"]], [curves["13/s"]])
    printed = io.StringIO()
    with contextlib.redirect_stdout(printed):
        rc.print_shifts(curves)
    line = next((x for x in printed.getvalue().splitlines()
                 if x.startswith("- spread/s to OFDM13/s")), "")
    try:
        rc.run(["predict", "--by", "carrier", "--from", "2/s", "--to", "13/s", "--fit",
                ",".join(paths.values()), paths[2]])
        withheld = False
    except rc.Refused:
        withheld = True
    four, four_mean = rc.shift([curves["2/s"]], [curves["4/s"]])
    plain = sum(v[0] for v in four.values()) / len(four)
    return [(mean is None and "poor" not in channels, "a channel never decided, no mean"),
            ("missing poor" in line, "the missing channel named"),
            (withheld, "no prediction through a three-channel shift"),
            (set(four) == set(rc.CHANNELS) and four_mean is not None and
             abs(four_mean - plain) < 1e-12, "the four channels weighed alike")]


def chirping(work):
    """Spread's chirp onto DQPSK's carrier scale: each channel's shift is DQPSK's own carrier shift
    (the chirp reads the channel SNR), a prediction through Poor's lands on DQPSK's Poor decodes,
    and a spread frame without a chirp (a file of the header before it) is left out."""
    shifts = {"awgn": 6.0, "good": 5.0, "moderate": 4.0, "poor": 3.0}
    paths = {r: os.path.join(work, f"chirp_{r}.csv") for r in (1, 3)}
    synthetic(paths[1], 1, 400, {c: 8.0 for c in rc.CHANNELS})
    synthetic(paths[3], 3, 400, shifts)
    curves = rc.read(list(paths.values()))
    channels, mean = rc.shift([curves["1/s"]], [curves["3/s"]], "chirp")
    to_dqpsk = rc.target_curve(curves["3/s"], "chirp")
    rows = [r for r in rc.predictions(curves, to_dqpsk, "chirp", "1/s", "3/s",
                                      channels["poor"][0]) if r[0] == "poor"]
    seeds = sum(n for _, _, n, _, _ in rows)
    predicted = sum(p * n for _, _, n, p, _ in rows) / seeds
    decoded = sum(d for *_, d in rows) / seeds
    before = os.path.join(work, "chirp_before.csv")
    synthetic(before, 1, 50, {c: 8.0 for c in rc.CHANNELS}, readings=2)
    old = rc.read([before])["1/s"]
    left = rc.predictions(dict(curves, **{"1/s": old}), to_dqpsk, "chirp", "1/s", "3/s", mean)
    shuffled = os.path.join(work, "chirp_shuffled.csv")
    with open(paths[1]) as source, open(shuffled, "w") as out:
        lines = source.read().splitlines()
        head = lines[0].split(",")
        out.write(",".join(head[:-3] + [head[-2], head[-3], head[-1]]) + "\n")
    try:
        rc.read([shuffled])
        refused = False
    except rc.Refused:
        refused = True
    return [(abs(mean - sum(shifts.values()) / 4) < 0.1 and
             all(abs(channels[c][0] - shifts[c]) < 0.15 for c in rc.CHANNELS),
             "the chirp's shift onto a carrier scale"),
            (seeds == len(curves["1/s"]) // 4 and abs(predicted - decoded) < 0.03,
             "a prediction by chirp"),
            (all(f.chirp is None for f in old) and not left,
             "a file before the chirp reads none, its frames left out"),
            (refused, "readings out of order refused")]


def prediction_file(path, first, spread, dqpsk, omit=None):
    """Each point decodes one, two or three of four seeds. DQPSK ends one SNR earlier."""
    with open(path, "w", newline="") as file:
        file.write(",".join(rc.HEADER + rc.READINGS) + "\n")
        for rung, geometry, points in ((2, spread, 3), (3, dqpsk, 2)):
            if geometry is None:
                continue
            for channel, snr, i in itertools.product(rc.CHANNELS, range(points), range(4)):
                if omit == "poor" and rung == 3 and channel == "poor":
                    continue
                chirp = "" if omit == "chirp" else snr
                file.write(f"r,{rung},{geometry},{channel},none,7.3,0,0,0,none,sim,s,{snr},"
                           f"{first + i},{int(i <= snr)},0,{(snr + 1) / 4},{snr},{chirp}\n")


def predicting(work):
    """The held-out arms may differ from each other. Each must match its own fitted curve."""
    fit, held = (os.path.join(work, name + ".csv") for name in ("fit", "held"))
    spread, dqpsk = "robust/callee", "robust/callee/ppm200"
    prediction_file(fit, 0, spread, dqpsk)
    args = ["predict", "--by", "chirp", "--from", "2/s", "--to", "3/s", "--fit", fit, held]
    checks = []
    cases = [(spread, dqpsk, None, ""), ("robust", dqpsk, None, "2/s geometry"),
             (spread, "robust/callee/ppm100", None, "3/s geometry"),
             (spread, None, None, "no held-out frames for 3/s"),
             (None, dqpsk, None, "no held-out frames for 2/s"),
             (spread, dqpsk, "chirp", "no held-out predictions")]
    for source, target, omit, why in cases:
        prediction_file(held, 4, source, target, omit)
        output = io.StringIO()
        try:
            with contextlib.redirect_stdout(output):
                rc.run(args)
            ok = not why and all(f"{c}: 2/2" in output.getvalue() for c in rc.CHANNELS)
        except rc.Refused as error:
            ok = bool(why) and why in str(error)
        checks.append((ok, f"predict from {source} to {target}, omitting {omit}"))
    prediction_file(held, 4, spread, dqpsk, omit="poor")
    output = io.StringIO()
    with contextlib.redirect_stdout(output):
        rc.run(args)
    checks.append(("poor: 0/2 points, missing 0, 1 dB" in output.getvalue() and
                   "good: 2/2" in output.getvalue(),
                   "a missing channel in the held-out targets"))
    return checks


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
              saturating() + separating(work) + steep() + deciding(work) + chirping(work) + predicting(work) +
              refusing(work))
    failed = [what for ok, what in checks if not ok]
    print("rate_curves: " + ("failed: " + ", ".join(failed) if failed else "passed"))
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
