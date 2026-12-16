#!/usr/bin/env python3
"""rate's robust decode curves from robust_fer --outcomes (docs/design/rate.md, The curves).

Usage: rate_curves.py fit FILE...
       rate_curves.py shift FILE...
       rate_curves.py predict --by information|carrier --from RUNG/ARM --to RUNG/ARM
                              --fit FILE[,FILE...] FILE...
       rate_curves.py --self-test WORK_DIR

A curve is the frames of one rung and arm (robust_fer's --tx-label), RUNG/ARM: "2/station"; a
frame counts if it has a reading. fit: P = 1 / (1 + e^(-(x - x50) / width)) by maximum likelihood
on the decodes, in bit information and in carrier SNR, the channels pooled under a uniform prior
(each channel's frames weighted to one total, whatever its grid), each channel's own beside; and
the AWGN frames' mean carrier SNR less their channel SNR (the offset). Intervals: the first DRAWS
rows of the pinned whole-seed resampler (sweep_statistics: a seed's frames share bits, channel and
noise), nearest ranks 2.5 % and 97.5 % of the draws with a curve (separable ones counted, left out).

shift: for each ordered pair of curves (FROM, TO), the dB added to FROM's carrier SNR to read it
on TO's scale (rate's kCarrierShiftDb). On each fading channel, the mean of TO's own reading less
FROM's over their paired frames (one channel, SNR and seed, both read), each SNR's mean weighted
by s (1 - s), s the share of its pairs TO decoded (where TO's odds decide; weighing each frame by
its own reading would select TO's noise); on AWGN, where a reading is its channel SNR plus the
modem's offset, TO's offset less FROM's. The pair's shift is the mean over the channels, the
curves' uniform prior.

predict: each frame of FROM in the files read at TO as rate reads it (--by information: its bit
information on TO's information curve; --by carrier: its carrier SNR plus the pair's shift on TO's
carrier curve; both from --fit), per channel and SNR the mean odds over FROM's frames with a
reading against TO's decoded share on the same seeds (a seed TO lacks is refused), marked "over" or
"under" outside that share's 95 % Wilson interval; each channel's line sums them.

Exit 1: a file of another header or a line of another width, a frame given twice, a curve that is
one setting no more (two geometries, filters or dials), a TO frame missing.
"""

import collections
import csv
import itertools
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


def weights(frames):
    """Each channel's weight per frame: every channel the frames cover weighs the same in all."""
    count = collections.Counter(f.channel for f in frames)
    return {c: len(frames) / (len(count) * n) for c, n in count.items()}


def logistic(frames, x_of, intervals=True):
    """The curve (x50, width) of frames on x_of(frame), the channels weighted alike, with its
    whole-seed 95 % intervals."""
    read_frames = [f for f in frames if x_of(f) is not None]
    if not read_frames:
        raise Refused(f"{len(frames)} frames, none with a reading: no curve")
    weight = weights(read_frames)
    data = [(x_of(f), 1.0 if f.decoded else 0.0, f.seed, weight[f.channel]) for f in read_frames]
    xs = [x for x, *_ in data]
    mean = sum(xs) / len(xs)
    scale = math.sqrt(sum((x - mean) ** 2 for x in xs) / len(xs)) or 1.0
    whole = newton([((x - mean) / scale, y, w) for x, y, _, w in data])
    if whole is None:
        raise Refused(f"{len(data)} frames: the decodes are separable, no curve")

    def curve(ab):
        return mean - ab[0] * scale / ab[1], scale / ab[1]

    if not intervals:
        return curve(whole)
    seeds = sorted({s for _, _, s, _ in data})
    by_seed = collections.defaultdict(list)
    for x, y, s, w in data:
        by_seed[s].append(((x - mean) / scale, y, w))
    draws = []
    for row in resample_indices(len(seeds))[:DRAWS]:
        counts = collections.Counter(seeds[i] for i in row)
        fit = newton([(z, y, w * c) for s, c in counts.items() for z, y, w in by_seed[s]], *whole)
        if fit:
            draws.append(curve(fit))
    return (curve(whole), interval(d[0] for d in draws), interval(d[1] for d in draws),
            DRAWS - len(draws))


def interval(values):
    """Nearest ranks 2.5 % and 97.5 % of the draws (a separable draw has none: left out)."""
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
    axes = {"information": lambda f: f.information, "carrier": lambda f: f.carrier}
    channels = [c for c in CHANNELS if any(f.channel == c for f in frames)]
    fitted = {axis: logistic(frames, x_of) for axis, x_of in axes.items()}
    fitted["per_channel"] = {axis: {c: logistic([f for f in frames if f.channel == c], x_of, False)
                                    for c in channels} for axis, x_of in axes.items()}
    return {**fitted, "offset": offset(frames),
            "frames": (sum(f.information is not None for f in frames), len(frames))}


def text(curve):
    (x50, width), (x_low, x_high), (w_low, w_high), separable = curve
    left_out = f" ({separable} of {DRAWS} draws separable, left out)" if separable else ""
    return (f"{x50:.3f} [{x_low:.3f}, {x_high:.3f}] / {width:.3f} "
            f"[{w_low:.3f}, {w_high:.3f}]{left_out}")


def print_fit(name, fitted):
    read_frames, frames = fitted["frames"]
    print(f"## {name}: {read_frames} of {frames} frames read\n")
    for axis, unit in (("information", "bit information"), ("carrier", "carrier SNR dB")):
        print(f"- {unit}, pooled: x50 / width {text(fitted[axis])}; per channel " + ", ".join(
            f"{c} {x50:.3f} / {w:.3f}" for c, (x50, w) in fitted["per_channel"][axis].items()))
    if fitted["offset"]:
        mean, (low, high), per_snr = fitted["offset"]
        print(f"- carrier over channel SNR, AWGN: {mean:.3f} dB [{low:.3f}, {high:.3f}]; per SNR "
              + ", ".join(f"{snr:g}: {v:.2f}" for snr, v in per_snr.items()))
    print()


def at(curve, x):
    x50, width = curve
    return 1.0 / (1.0 + math.exp(-min(max((x - x50) / width, -700.0), 700.0)))


def shift(frames_from, frames_to):
    """({channel: (dB, pairs)}, their mean): FROM's carrier SNR onto TO's scale (shift, in the
    module's notes); AWGN's pairs are None (the offsets')."""
    own = {(f.channel, f.snr, f.seed): f for f in frames_to
           if f.channel != "awgn" and f.carrier is not None}
    points = collections.defaultdict(list)
    for f in frames_from:
        to = own.get((f.channel, f.snr, f.seed))
        if f.carrier is not None and to:
            points[f.channel, f.snr].append((to.carrier - f.carrier, to.decoded))
    sums = collections.defaultdict(lambda: [0.0, 0.0, 0])
    for (channel, _), pairs in points.items():
        share = sum(d for _, d in pairs) / len(pairs)
        weight = share * (1.0 - share)
        for k, v in enumerate((weight * sum(x for x, _ in pairs) / len(pairs), weight, len(pairs))):
            sums[channel][k] += v
    channels = {c: (t[0] / t[1], t[2]) for c, t in sums.items() if t[1] > 0.0}
    offset_from, offset_to = offset(frames_from), offset(frames_to)
    if offset_from and offset_to:
        channels["awgn"] = (offset_to[0] - offset_from[0], None)
    return (channels, sum(v[0] for v in channels.values()) / len(channels)) if channels else None


def print_shifts(curves):
    for source in sorted(curves):
        for target in sorted(curves):
            found = source != target and shift(curves[source], curves[target])
            if found:
                channels, mean = found
                print(f"- {source} to {target}: {mean:+.2f} dB (mean of {len(channels)}); "
                      + ", ".join(f"{c} {channels[c][0]:+.2f} ({channels[c][1] or 'offsets'})"
                                  for c in CHANNELS if c in channels))


def odds(fitted_to, by, frame, carrier_shift):
    """FROM's frame read at TO, as rate::decodeOdds reads it; None without the reading."""
    x = frame.information if by == "information" else (
        None if frame.carrier is None else frame.carrier + carrier_shift)
    return None if x is None else at(fitted_to[by][0], x)


def predictions(curves, fits, by, source, target, carrier_shift=None):
    """[(channel, snr, seeds, predicted, decoded)] at every point both curves have, over FROM's
    frames with a reading there."""
    targets = {(f.channel, f.snr, f.seed): f.decoded for f in curves[target]}
    shared = {key[:2] for key in targets}
    points = collections.defaultdict(list)
    for frame in curves[source]:
        p = odds(fits[target], by, frame, carrier_shift)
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
        mark = " over" if predicted > high and error > 0 else (
            " under" if predicted < low and error < 0 else "")
        print(f"| {channel} | {snr:g} | {n} | {predicted:.3f} | {decoded / n:.3f} | "
              f"{low:.3f}-{high:.3f} | {error:+.3f}{mark} |")
        summary[channel].append((error, snr, mark.strip()))
    print()
    for channel, points in summary.items():
        high, low = max(points), min(points)
        print(f"- {channel}: error {high[0]:+.3f} at {high[1]:g} dB to {low[0]:+.3f} at "
              f"{low[1]:g} dB; of {len(points)} points {sum(p[2] == 'over' for p in points)} "
              f"over, {sum(p[2] == 'under' for p in points)} under")


def run(args):
    if args[:1] == ["fit"] and len(args) > 1:
        for name, frames in sorted(read(args[1:]).items()):
            print_fit(name, curves_of(frames))
        return 0
    if args[:1] == ["shift"] and len(args) > 1:
        print_shifts(read(args[1:]))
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
    source, target, by = options["--from"], options["--to"], options["--by"]
    found = by == "carrier" and shift(fit_curves[source], fit_curves[target])
    if by == "carrier" and not found:
        raise Refused(f"--fit gives no shift from {source} to {target}")
    carrier_shift = found[1] if found else None
    print_predictions(predictions(read(args[9:]), fits, by, source, target, carrier_shift), by,
                      source, target)
    return 0


def synthetic(path, rung, seeds, shifts, x50s=None):
    """A curve of known truth on each channel of `shifts`: carrier SNR = SNR + its shift +
    N(0, 0.5), decoded with probability logistic(carrier; the channel's x50 in `x50s`, else 3,
    0.4), information = carrier / 20 + 0.1."""
    stream = splitmix64(rung)
    with open(path, "w", newline="") as file:
        file.write(",".join(HEADER) + "\n")
        for (channel, offset), snr in itertools.product(shifts.items(), range(-6, 0)):
            for seed in range(seeds):
                u = [(next(stream) >> 11) / 2.0 ** 53 for _ in range(3)]
                carrier = snr + offset + 0.5 * math.sqrt(-2 * math.log(u[0] or 1e-300)) * math.cos(
                    2 * math.pi * u[1])
                decoded = u[2] < at(((x50s or {}).get(channel, 3.0), 0.4), carrier)
                file.write(f"r,{rung},robust,{channel},none,7.3,0,0,0,none,sim,s,{snr},{seed},"
                           f"{int(decoded)},0,{carrier / 20 + 0.1:.5f},{carrier:.4f}\n")


def self_test(work):
    """A known curve and offset come back inside their intervals; a channel's frame count does
    not move a pooled curve; each pair's shift is its channels' mean, AWGN's through the offsets;
    a curve read through its shift predicts another where that shift is exact; a line of another
    width is refused."""
    os.makedirs(work, exist_ok=True)
    one, two = os.path.join(work, "one.csv"), os.path.join(work, "two.csv")
    synthetic(one, 1, 400, {"awgn": 8.0, "poor": 8.0})
    synthetic(two, 2, 400, {"awgn": 6.0, "poor": 5.0})
    fitted = curves_of(read([one])["1/s"])
    (x50, width), (x_low, x_high), (w_low, w_high), _ = fitted["carrier"]
    mean, (low, high), _ = fitted["offset"]
    checks = [(x_low <= 3.0 <= x_high and w_low <= 0.4 <= w_high, "the carrier curve"),
              (low <= 8.0 <= high and abs(mean - 8.0) < 0.1, "the offset"),
              (abs(fitted["information"][0][0] - 0.25) < 0.01, "the information curve")]
    curves, pairs = read([one, two]), (("1/s", "2/s"), ("2/s", "1/s"))
    fits = {n: curves_of(f) for n, f in curves.items()}
    (down, down_mean), (up, up_mean) = (shift(curves[a], curves[b]) for a, b in pairs)
    checks += [(abs(down["poor"][0] + 3.0) < 0.1 and abs(up["awgn"][0] - 2.0) < 0.1,
                "the channels' shifts"),
               (abs(down_mean + 2.5) < 0.1 and abs(up_mean - 2.5) < 0.1, "the pooled shifts")]
    three = os.path.join(work, "three.csv")
    synthetic(three, 3, 400, {"awgn": 8.0, "good": 8.0}, {"good": 5.0})
    frames = read([three])["3/s"]
    thinned = [f for f in frames if f.channel == "awgn" or f.seed < 100]
    pooled = [logistic(f, lambda f: f.carrier, False)[0] for f in (frames, thinned)]
    checks.append((abs(pooled[0] - pooled[1]) < 0.15, "a uniform prior over the channels"))
    rows = [r for r in predictions(curves, fits, "carrier", "1/s", "2/s", down["poor"][0])
            if r[0] == "poor"]
    expected = sum(d for *_, d in rows) / sum(n for _, _, n, _, _ in rows)
    predicted = sum(p * n for _, _, n, p, _ in rows) / sum(n for _, _, n, _, _ in rows)
    checks.append((abs(predicted - expected) < 0.03, "a prediction through its shift"))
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
