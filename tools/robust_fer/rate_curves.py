#!/usr/bin/env python3
"""rate's robust decode curves from robust_fer --outcomes (docs/design/rate.md, The curves).

Usage: rate_curves.py fit FILE...
       rate_curves.py predict --by information|carrier --from RUNG/ARM --to RUNG/ARM
                              --fit FILE[,FILE...] FILE...
       rate_curves.py --self-test WORK_DIR

A curve is the frames of one rung and arm (robust_fer's --tx-label), RUNG/ARM: "2/station". Every
frame with a reading counts (a frame whose chirp rx never reported has none, and is no point on
either axis). Each curve is the logistic P = 1 / (1 + e^(-(x - x50) / width)) fitted by maximum
likelihood to the frames' decodes:
- bit information: the frames of every channel together (the channels agree there);
- carrier SNR: each channel's, and the worst channel's (the highest x50), safe on every channel;
- the carrier SNR over the channel SNR on AWGN (rate's carrierOverChannelDb): the mean of each
  frame's carrier SNR less its point's SNR.
Intervals: the first DRAWS rows of the pinned whole-seed resampler (sweep_statistics: a seed's
frames share bits, channel and noise across a run's points), nearest ranks 2.5 % and 97.5 % of the
draws that have a curve (a draw whose decodes are separable has none: counted and printed).

predict: each frame of FROM in the files, read at TO through TO's fitted curve (--by
information: FROM's bit information on TO's information curve, as rate reads a rung of its own
modulation; --by carrier: FROM's carrier SNR less FROM's offset plus TO's, on TO's worst-channel
curve), against TO's frames on the same seeds: per channel and SNR the mean predicted odds over
FROM's frames with a reading, and the share of TO's frames on those seeds that decoded (the
points both curves have; a seed TO lacks there is refused). A
prediction above the decoded share and its 95 % Wilson interval is marked "over" (a climb into
failures); each channel's line gives the error's range and the points over. Exit 1: a file of another header or a line of another width, a frame given twice, a
curve that is one setting no more (two geometries, filters or dials), a TO frame missing.
"""

import collections
import csv
import math
import os
import sys

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), os.pardir,
                                "sweep_common"))
from sweep_statistics import nearest_rank, resample_indices, splitmix64, wilson  # noqa: E402

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,tx,snr_db,seed,decoded,residual_read,bit_information,carrier_snr_db").split(",")
SETTING = ("geometry", "if_filter", "dial_hz")  # one value per curve
CHANNELS = ("awgn", "good", "moderate", "poor")
DRAWS = 1000  # bootstrap draws: nearest ranks 2.5 % and 97.5 % bound the 95 % interval


class Refused(Exception):
    pass


Frame = collections.namedtuple("Frame", "channel snr seed decoded information carrier")


def number(text):
    return float(text) if text != "" else None


def read(paths):
    """{"rung/arm": [Frame]} from robust_fer's outcome files, each curve one setting."""
    curves, settings, seen = collections.defaultdict(list), {}, set()
    for path in paths:
        with open(path, newline="") as file:
            rows = csv.reader(file)
            if next(rows, None) != HEADER:
                raise Refused(f"{path}: not robust_fer's outcomes header (with the readings)")
            for line_number, row in enumerate(rows, start=2):
                if len(row) != len(HEADER):
                    raise Refused(f"{path}:{line_number}: {len(row)} fields, not {len(HEADER)}")
                line = dict(zip(HEADER, row))
                name = f"{line['rung']}/{line['tx']}"
                setting = tuple(line[c] for c in SETTING)
                if settings.setdefault(name, setting) != setting:
                    raise Refused(f"{path}:{line_number}: {name} at {setting} and {settings[name]}")
                frame = Frame(line["channel"], float(line["snr_db"]), int(line["seed"]),
                              line["decoded"] == "1", number(line["bit_information"]),
                              number(line["carrier_snr_db"]))
                if (name, frame.channel, frame.snr, frame.seed) in seen:
                    raise Refused(f"{path}:{line_number}: {name} frame given twice")
                seen.add((name, frame.channel, frame.snr, frame.seed))
                curves[name].append(frame)
    return curves


def newton(points, a=0.0, b=1.0):
    """(a, b) maximizing sum w log P(y | sigma(a + b z)) over points [(z, y, w)]; None when the
    decodes are separable (the likelihood has no maximum) or it does not settle."""
    for _ in range(100):
        ga = gb = haa = hab = hbb = 0.0
        for z, y, w in points:
            p = 1.0 / (1.0 + math.exp(-min(max(a + b * z, -700.0), 700.0)))
            r, v = w * (y - p), w * p * (1.0 - p)
            ga, gb, haa, hab, hbb = ga + r, gb + r * z, haa + v, hab + v * z, hbb + v * z * z
        det = haa * hbb - hab * hab
        if det <= 0.0:
            return None
        da, db = (hbb * ga - hab * gb) / det, (haa * gb - hab * ga) / det
        a, b = a + da, b + db
        if abs(b) > 1e6:
            return None
        if abs(da) + abs(db) < 1e-10:
            return a, b
    return None


def logistic(frames, x_of, intervals=True):
    """The curve (x50, width) of frames on x_of(frame), with its whole-seed 95 % intervals."""
    data = [(x_of(f), 1.0 if f.decoded else 0.0, f.seed) for f in frames if x_of(f) is not None]
    if not data:
        raise Refused(f"{len(frames)} frames, none with a reading: no curve")
    xs = [x for x, _, _ in data]
    mean = sum(xs) / len(xs)
    scale = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs)) or 1.0
    whole = newton([((x - mean) / scale, y, 1.0) for x, y, _ in data])
    if whole is None:
        raise Refused(f"{len(data)} frames: the decodes are separable, no curve")

    def curve(ab):
        return mean - ab[0] * scale / ab[1], scale / ab[1]

    if not intervals:
        return curve(whole)
    seeds = sorted({s for _, _, s in data})
    by_seed = collections.defaultdict(list)
    for x, y, s in data:
        by_seed[s].append(((x - mean) / scale, y))
    draws = []
    for row in resample_indices(len(seeds))[:DRAWS]:
        counts = collections.Counter(seeds[i] for i in row)
        fit = newton([(z, y, c) for s, c in counts.items() for z, y in by_seed[s]], *whole)
        if fit:
            draws.append(curve(fit))
    return (curve(whole), interval(d[0] for d in draws), interval(d[1] for d in draws),
            DRAWS - len(draws))


def interval(values):
    """Nearest ranks 2.5 % and 97.5 % of the draws (a separable draw has no curve: left out and
    counted)."""
    kept = sorted(values)
    return nearest_rank(kept, 0.025), nearest_rank(kept, 0.975)


def offset(frames):
    """The AWGN frames' carrier SNR over their channel SNR: its mean, whole-seed interval and the
    mean at each SNR (a reading that leaves the line shows there)."""
    data = [(f.seed, f.snr, f.carrier - f.snr) for f in frames
            if f.channel == "awgn" and f.carrier is not None]
    if not data:
        return None
    per_seed = collections.defaultdict(lambda: [0.0, 0])
    per_snr = collections.defaultdict(list)
    for seed, snr, d in data:
        per_seed[seed][0] += d
        per_seed[seed][1] += 1
        per_snr[snr].append(d)
    seeds = sorted(per_seed)
    draws = []
    for row in resample_indices(len(seeds))[:DRAWS]:
        total = [sum(per_seed[seeds[i]][k] for i in row) for k in (0, 1)]
        draws.append(total[0] / total[1])
    return (sum(d for _, _, d in data) / len(data), interval(draws),
            {snr: sum(v) / len(v) for snr, v in sorted(per_snr.items())})


def curves_of(frames):
    """Every fitted quantity of one curve's frames."""
    channels = [c for c in CHANNELS if any(f.channel == c for f in frames)]
    carrier = {c: logistic([f for f in frames if f.channel == c], lambda f: f.carrier)
               for c in channels}
    worst = max(channels, key=lambda c: carrier[c][0][0])
    return {"information": logistic(frames, lambda f: f.information),
            "per_channel": {c: logistic([f for f in frames if f.channel == c],
                                        lambda f: f.information, False) for c in channels},
            "carrier": carrier, "worst": worst, "offset": offset(frames),
            "frames": (sum(f.information is not None for f in frames), len(frames))}


def text(curve):
    (x50, width), (x_low, x_high), (w_low, w_high), separable = curve
    left_out = f" ({separable} of {DRAWS} draws separable, left out)" if separable else ""
    return (f"{x50:.3f} [{x_low:.3f}, {x_high:.3f}] / {width:.3f} "
            f"[{w_low:.3f}, {w_high:.3f}]{left_out}")


def print_fit(name, fitted):
    read_frames, frames = fitted["frames"]
    print(f"## {name}: {read_frames} of {frames} frames read\n")
    print(f"- bit information, pooled: x50 / width {text(fitted['information'])}")
    print("- bit information x50 per channel: " + ", ".join(
        f"{c} {v[0]:.3f}" for c, v in fitted["per_channel"].items()))
    for channel, curve in fitted["carrier"].items():
        worst = " (worst)" if channel == fitted["worst"] else ""
        print(f"- carrier SNR dB, {channel}{worst}: x50 / width {text(curve)}")
    if fitted["offset"]:
        mean, (low, high), per_snr = fitted["offset"]
        print(f"- carrier over channel SNR, AWGN: {mean:.3f} dB [{low:.3f}, {high:.3f}]; per SNR "
              + ", ".join(f"{snr:g}: {v:.2f}" for snr, v in per_snr.items()))
    print()


def odds(fitted_from, fitted_to, by, frame):
    """FROM's frame read at TO, as rate::decodeOdds reads it; None without the reading."""
    if by == "information":
        x50, width = fitted_to["information"][0]
        x = frame.information
    else:
        x50, width = fitted_to["carrier"][fitted_to["worst"]][0]
        x = (None if frame.carrier is None or not fitted_from["offset"] or not fitted_to["offset"]
             else frame.carrier - fitted_from["offset"][0] + fitted_to["offset"][0])
    return None if x is None else 1.0 / (1.0 + math.exp(-(x - x50) / width))


def predictions(curves, fits, by, source, target):
    """[(channel, snr, seeds, predicted, decoded)] at every point both curves have, over FROM's
    frames with a reading there."""
    targets = {(f.channel, f.snr, f.seed): f.decoded for f in curves[target]}
    shared = {key[:2] for key in targets}
    points = collections.defaultdict(list)
    for frame in curves[source]:
        p = odds(fits[source], fits[target], by, frame)
        key = (frame.channel, frame.snr, frame.seed)
        if p is None or key[:2] not in shared:
            continue
        if key not in targets:
            raise Refused(f"{target} has no frame at {key}")
        points[key[:2]].append((p, targets[key]))
    return [(c, snr, len(v), sum(p for p, _ in v) / len(v), sum(d for _, d in v))
            for (c, snr), v in sorted(points.items(), key=lambda kv: (CHANNELS.index(kv[0][0]),
                                                                       kv[0][1]))]


def print_predictions(rows, by, source, target):
    print(f"Predicted from {source} by {by}, against {target} on the same seeds:\n")
    print("| channel | SNR dB | seeds | predicted | decoded | decoded 95 % | error |")
    print("| --- | ---: | ---: | ---: | ---: | --- | ---: |")
    summary = collections.defaultdict(list)
    for channel, snr, n, predicted, decoded in rows:
        low, high = wilson(decoded, n)
        error = predicted - decoded / n
        mark = " over" if predicted > high and error > 0 else ""
        print(f"| {channel} | {snr:g} | {n} | {predicted:.3f} | {decoded / n:.3f} | "
              f"{low:.3f}-{high:.3f} | {error:+.3f}{mark} |")
        summary[channel].append((error, snr, bool(mark)))
    print()
    for channel, points in summary.items():
        high, low = max(points), min(points)
        print(f"- {channel}: error {high[0]:+.3f} at {high[1]:g} dB to {low[0]:+.3f} at "
              f"{low[1]:g} dB; {sum(p[2] for p in points)} of {len(points)} points over")


def run(args):
    if args[:1] == ["fit"] and len(args) > 1:
        for name, frames in sorted(read(args[1:]).items()):
            print_fit(name, curves_of(frames))
        return 0
    head = args[1:9]
    options = dict(zip(head[0::2], head[1::2])) if args[:1] == ["predict"] else {}
    if len(args) < 10 or set(options) != {"--by", "--from", "--to", "--fit"} or options[
            "--by"] not in ("information", "carrier"):
        print(__doc__, file=sys.stderr)
        return 2
    fit_curves = read(options["--fit"].split(","))
    fits = {n: curves_of(fit_curves[n]) for n in (options["--from"], options["--to"])
            if n in fit_curves}
    if len(fits) < (1 if options["--from"] == options["--to"] else 2):
        raise Refused("--fit holds no frames of --from or --to")
    print_predictions(predictions(read(args[9:]), fits, options["--by"], options["--from"],
                                  options["--to"]), options["--by"], options["--from"],
                      options["--to"])
    return 0


def synthetic(path, rung, seeds, shift):
    """A curve of known truth: carrier SNR = SNR + shift + N(0, 0.5), decoded with probability
    logistic(carrier; 3, 0.4), information = carrier / 20 + 0.1."""
    stream = splitmix64(rung)
    with open(path, "w", newline="") as file:
        file.write(",".join(HEADER) + "\n")
        for snr in (-6.0, -5.0, -4.0, -3.0, -2.0, -1.0):
            for seed in range(seeds):
                u = [(next(stream) >> 11) / 2.0 ** 53 for _ in range(3)]
                carrier = snr + shift + 0.5 * math.sqrt(-2 * math.log(u[0] or 1e-300)) * math.cos(
                    2 * math.pi * u[1])
                decoded = u[2] < 1.0 / (1.0 + math.exp(-(carrier - 3.0) / 0.4))
                file.write(f"r,{rung},robust,awgn,none,7.3,0,0,0,none,sim,s,{snr:g},{seed},"
                           f"{int(decoded)},0,{carrier / 20 + 0.1:.5f},{carrier:.4f}\n")


def self_test(work):
    """A known curve and offset come back inside their intervals; a curve read through another
    curve's offsets predicts it; a line of another width is refused."""
    os.makedirs(work, exist_ok=True)
    one, two = os.path.join(work, "one.csv"), os.path.join(work, "two.csv")
    synthetic(one, 1, 400, 8.0)
    synthetic(two, 2, 400, 6.0)
    fitted = curves_of(read([one])["1/s"])
    (x50, width), (x_low, x_high), (w_low, w_high), _ = fitted["carrier"]["awgn"]
    mean, (low, high), _ = fitted["offset"]
    checks = [(x_low <= 3.0 <= x_high and w_low <= 0.4 <= w_high, "the carrier curve"),
              (low <= 8.0 <= high and abs(mean - 8.0) < 0.1, "the offset"),
              (abs(fitted["information"][0][0] - 0.25) < 0.01, "the information curve")]
    fits = {n: curves_of(f) for n, f in read([one, two]).items()}
    rows = predictions(read([one, two]), fits, "carrier", "1/s", "2/s")
    expected = sum(d for *_, d in rows) / sum(n for _, _, n, _, _ in rows)
    predicted = sum(p * n for _, _, n, p, _ in rows) / sum(n for _, _, n, _, _ in rows)
    checks.append((abs(predicted - expected) < 0.03, "a prediction through two offsets"))
    with open(one, "a") as file:
        file.write("r,1,robust,awgn\n")
    try:
        read([one])
        checks.append((False, "a short line is refused"))
    except Refused:
        pass
    failed = [what for ok, what in checks if not ok]
    print("rate_curves self-test: " + ("failed: " + ", ".join(failed) if failed else "passed"))
    return 1 if failed else 0


def main():
    args = sys.argv[1:]
    try:
        if args[:1] == ["--self-test"] and len(args) == 2:
            return self_test(args[1])
        return run(args)
    except Refused as error:
        print(f"rate_curves: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
