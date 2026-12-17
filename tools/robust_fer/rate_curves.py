#!/usr/bin/env python3
"""rate's robust decode curves from robust_fer --outcomes (docs/design/rate.md, The curves).

Usage: rate_curves.py fit FILE...
       rate_curves.py shift FILE...
       rate_curves.py predict --by information|carrier|chirp --from RUNG/ARM --to RUNG/ARM
                              --fit FILE[,FILE...] FILE...

A curve is the frames of one rung and arm (robust_fer's --tx-label), RUNG/ARM: "2/station"; a
frame counts if it has a reading (its bit information: an event at the frame's own shape, the only
frames rate reads). fit: P = 1 / (1 + e^(-(x - x50) / width)) by maximum likelihood on the
decodes, in bit information and in carrier SNR, the channels pooled under a uniform prior (each
channel's frames weighted to one total, whatever its grid), each channel's own beside; and the
AWGN frames' mean carrier SNR less their channel SNR (the offset). Intervals: the first DRAWS
rows of the pinned whole-seed resampler (sweep_statistics: a seed's frames share bits, channel and
noise), nearest ranks 2.5 % and 97.5 % of the draws with a curve (separable ones counted, left out).

shift: for each ordered pair of modems (FROM, TO) of one arm, the dB added to FROM's carrier SNR
to read it on TO's scale (rate's kCarrierShiftDb, keyed as it is: by modem, every curve of a modem
pooled; MODEMS, every OFDM rung its own modem, OFDM-to-OFDM pairs not printed; frames paired at one
channel, SNR, seed and dial; the mean only when all four channels give one, else "incomplete"). On each fading channel, the mean of TO's own reading less FROM's over their
paired frames (one channel, SNR and seed, both read), each TO curve's SNR's mean weighted by
s (1 - s), s the share of its pairs TO decoded (where TO's odds decide; weighing each frame by its
own reading would select TO's noise); on AWGN, where a reading is its channel SNR plus the modem's
offset, TO's offset less FROM's. The pair's shift is the mean over the channels, the curves'
uniform prior. The same for each robust modem's chirp: its frames' chirp channel SNR (the
Connect's reading, what the connect pick reads) onto every modem's carrier scale, its own's too.

predict: each frame of FROM in the files read at TO as rate reads it (--by information: its bit
information on TO's information curve; --by carrier: its carrier SNR plus the pair's shift on TO's
carrier curve, odds 0 without a carrier SNR; --by chirp: its chirp's channel SNR plus the chirp's
shift on TO's carrier curve, a frame without one left out, as the connect pick keeps the
configured rung; all from --fit), per channel and SNR the mean odds
over FROM's frames with a reading against TO's decoded share on the same seeds (a seed TO lacks
is refused), marked "over" or "under" outside that share's 95 % Wilson interval; each channel's
line sums them.

A file's readings follow the outcome in the order they were added (READINGS); one of an earlier
header, with the first two, reads the later ones as none.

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
from sweep_statistics import nearest_rank, resample_indices, wilson  # noqa: E402

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,tx,snr_db,seed,decoded,residual_read").split(",")
READINGS = ["bit_information", "carrier_snr_db", "chirp_snr_db"]
# One value per curve: its geometry, filter, dial and the receiver's settings.
SETTING = ("geometry", "if_filter", "dial_hz", "pilot_spacing", "advance", "lock_error", "prior",
           "noise")
CHANNELS = ("awgn", "good", "moderate", "poor")
# Each robust rung's modem, robust_fer's name for it (base/rung.hpp's catalog; test_rate_curves.py
# checks it against robust_fer's rows): rate keys its carrier shifts by modem.
ROBUST_MODEMS = {"1": "spread", "2": "spread", "3": "DQPSK"}
# Every OFDM rung its own modem (rate.md, The crossing and the connect pick): its held clip and
# limit set where its LTS reads against the PEP, so no two share a carrier shift.
MODEMS = {**ROBUST_MODEMS, **{str(r): f"OFDM{r}" for r in range(4, 14)}}
DRAWS = 1000  # bootstrap draws: nearest ranks 2.5 % and 97.5 % bound the 95 % interval


class Refused(Exception):
    pass


Frame = collections.namedtuple("Frame", "channel snr seed decoded information carrier dial chirp")


def number(text):
    return float(text) if text != "" else None


def read(paths):
    """{"rung/arm": [Frame]} from robust_fer's outcome files, each curve one setting."""
    curves, settings, seen = collections.defaultdict(list), {}, set()
    for path in paths:
        with open(path, newline="") as file:
            rows = csv.reader(file)
            header = next(rows, None) or []
            readings = header[len(HEADER):]
            if header[:len(HEADER)] != HEADER or len(readings) < 2 or readings != READINGS[
                    :len(readings)]:
                raise Refused(f"{path}: not robust_fer's outcomes header (with the readings)")
            for line_number, row in enumerate(rows, start=2):
                if len(row) != len(header):
                    raise Refused(f"{path}:{line_number}: {len(row)} fields, not {len(header)}")
                line = dict(zip(header, row))
                name = f"{line['rung']}/{line['tx']}"
                setting = tuple(line[c] for c in SETTING)
                if settings.setdefault(name, setting) != setting:
                    raise Refused(f"{path}:{line_number}: {name} at {setting} and {settings[name]}")
                frame = Frame(line["channel"], float(line["snr_db"]), int(line["seed"]),
                              line["decoded"] == "1", number(line["bit_information"]),
                              number(line["carrier_snr_db"]), float(line["dial_hz"]),
                              number(line.get("chirp_snr_db", "")))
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


def offset(frames, x_of=lambda f: f.carrier):
    """The AWGN frames' reading (their carrier SNR) over their channel SNR: its mean, whole-seed
    interval and the mean at each SNR (a reading that leaves the line shows there)."""
    data = [(f.seed, f.snr, x_of(f) - f.snr) for f in frames
            if f.channel == "awgn" and x_of(f) is not None]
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


def channel_curve(frames, x_of):
    """One channel's curve, shown beside the pooled one and never used: None when its decodes are
    separable (a waterfall steeper than the SNR grid, as AWGN's on OFDM)."""
    try:
        return logistic(frames, x_of, False)
    except Refused:
        return None


AXES = {"information": lambda f: f.information, "carrier": lambda f: f.carrier}
# What a frame is read by on another rung's curve: one of the axes, or its chirp's channel SNR on
# the carrier curve (the Connect's reading, for the connect pick).
READ_BY = {**AXES, "chirp": lambda f: f.chirp}
CURVE_OF = {"information": "information", "carrier": "carrier", "chirp": "carrier"}


def curves_of(frames):
    """Every fitted quantity of one curve's frames."""
    axes = AXES
    channels = [c for c in CHANNELS if any(f.channel == c for f in frames)]
    fitted = {axis: logistic(frames, x_of) for axis, x_of in axes.items()}
    fitted["per_channel"] = {axis: {c: channel_curve([f for f in frames if f.channel == c], x_of)
                                    for c in channels} for axis, x_of in axes.items()}
    return {**fitted, "offset": offset(frames), "chirp_offset": offset(frames, READ_BY["chirp"]),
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
            f"{c} {curve[0]:.3f} / {curve[1]:.3f}" if curve else f"{c} separable"
            for c, curve in fitted["per_channel"][axis].items()))
    for key, reading in (("offset", "carrier"), ("chirp_offset", "chirp")):
        if fitted[key]:
            mean, (low, high), per_snr = fitted[key]
            print(f"- {reading} over channel SNR, AWGN: {mean:.3f} dB [{low:.3f}, {high:.3f}]; "
                  "per SNR " + ", ".join(f"{snr:g}: {v:.2f}" for snr, v in per_snr.items()))
    print()


def at(curve, x):
    x50, width = curve
    return 1.0 / (1.0 + math.exp(-min(max((x - x50) / width, -700.0), 700.0)))


def modem(name):
    """(modem, arm) of curve RUNG/ARM: the key rate's carrier shifts have."""
    rung, arm = name.split("/", 1)
    if rung not in MODEMS:
        raise Refused(f"{name}: rung {rung} has no modem")
    return MODEMS[rung], arm


def pooled(curves, key):
    """Every curve of one (modem, arm), as one shift pools them: [[Frame], ...]."""
    return [frames for name, frames in sorted(curves.items()) if modem(name) == key]


def shift(sources, targets, by="carrier"):
    """({channel: (dB, pairs)}, their mean): FROM's curves' carrier SNR (by chirp: their chirp's
    channel SNR) onto TO's carrier scale (shift, in the module's notes); AWGN's pairs are None (the
    offsets'). Frames pair on one channel, SNR, seed and dial. The mean is None unless all four
    channels gave one (a channel where TO never decides, or never fails, has no weight: the curves'
    uniform prior needs every channel)."""
    x_of = READ_BY[by]
    sums = collections.defaultdict(lambda: [0.0, 0.0, 0])
    for frames_to in targets:
        own = {(f.channel, f.snr, f.seed, f.dial): f for f in frames_to
               if f.channel != "awgn" and f.carrier is not None}
        points = collections.defaultdict(list)
        for f in itertools.chain.from_iterable(sources):
            to = own.get((f.channel, f.snr, f.seed, f.dial))
            if x_of(f) is not None and to:
                points[f.channel, f.snr].append((to.carrier - x_of(f), to.decoded))
        for (channel, _), pairs in points.items():
            share = sum(d for _, d in pairs) / len(pairs)
            weight = share * (1.0 - share)
            for k, v in enumerate((weight * sum(x for x, _ in pairs) / len(pairs), weight,
                                   len(pairs))):
                sums[channel][k] += v
    channels = {c: (t[0] / t[1], t[2]) for c, t in sums.items() if t[1] > 0.0}
    offset_from = offset(list(itertools.chain.from_iterable(sources)), x_of)
    offset_to = offset(list(itertools.chain.from_iterable(targets)))
    if offset_from and offset_to:
        channels["awgn"] = (offset_to[0] - offset_from[0], None)
    if not channels:
        return None
    complete = all(c in channels for c in CHANNELS)
    return channels, (sum(v[0] for v in channels.values()) / len(channels) if complete else None)


def pair_shift(curves, source, target, by="carrier"):
    """The shift rate reads curve SOURCE at TARGET through: its modem's to TARGET's modem's."""
    return shift(pooled(curves, modem(source)), pooled(curves, modem(target)), by)


def print_shifts(curves):
    keys = sorted({modem(name) for name in curves})
    carried = [(s, t, "carrier") for s, t in itertools.permutations(keys, 2)
               if s[1] == t[1] and not all(k[0].startswith("OFDM") for k in (s, t))]
    # rate carries a carrier SNR only across a modem change that is not OFDM to OFDM; a chirp's
    # reading (a robust modem's: the Connect's) onto every modem's carrier scale, its own's too.
    chirped = [(s, t, "chirp") for s, t in itertools.product(keys, keys)
               if s[1] == t[1] and any(f.chirp is not None for c in pooled(curves, s) for f in c)]
    for source, target, by in carried + chirped:
        found = shift(pooled(curves, source), pooled(curves, target), by)
        if found:
            channels, mean = found
            missing = [c for c in CHANNELS if c not in channels]
            total = f"{mean:+.2f} dB (mean of 4)" if mean is not None else (
                "incomplete, missing " + ", ".join(missing))
            reading = " chirp" if by == "chirp" else ""
            print(f"- {'/'.join(source)}{reading} to {'/'.join(target)}: {total}; " + ", ".join(
                f"{c} {channels[c][0]:+.2f} ({channels[c][1] or 'offsets'})"
                for c in CHANNELS if c in channels))


def target_curve(frames, by):
    """TO's pooled curve (x50, width) on the axis FROM is read on: all a prediction needs, so a
    separable curve on the other axis refuses nothing."""
    return logistic(frames, AXES[CURVE_OF[by]], False)


def odds(curve_to, by, frame, shift_db):
    """FROM's frame read at TO's curve, as rate reads it: None without a reading (rate never sees
    the frame) or, by chirp, without a chirp of its own (the connect pick keeps the configured
    rung); 0 by carrier without a carrier SNR (no payload symbol heard)."""
    if frame.information is None:
        return None
    if by == "information":
        return at(curve_to, frame.information)
    x = READ_BY[by](frame)
    if x is None:
        return None if by == "chirp" else 0.0
    return at(curve_to, x + shift_db)


def predictions(curves, curve_to, by, source, target, shift_db=None):
    """[(channel, snr, seeds, predicted, decoded)] at every point both curves have, over FROM's
    frames with a reading there."""
    targets = {(f.channel, f.snr, f.seed, f.dial): f.decoded for f in curves[target]}
    shared = {key[:2] for key in targets}
    points = collections.defaultdict(list)
    for frame in curves[source]:
        p = odds(curve_to, by, frame, shift_db)
        key = (frame.channel, frame.snr, frame.seed, frame.dial)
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
            "--by"] not in READ_BY:
        print(__doc__, file=sys.stderr)
        return 2
    fit_curves = read(options["--fit"].split(","))
    source, target, by = options["--from"], options["--to"], options["--by"]
    if source not in fit_curves or target not in fit_curves:
        raise Refused("--fit holds no frames of --from or --to")
    found = by != "information" and pair_shift(fit_curves, source, target, by)
    if by != "information" and (not found or found[1] is None):
        raise Refused(f"--fit gives no four-channel {by} shift from {source} to {target}")
    shift_db = found[1] if found else None
    curve_to = target_curve(fit_curves[target], by)
    print_predictions(predictions(read(args[9:]), curve_to, by, source, target, shift_db), by,
                      source, target)
    return 0


def main():
    try:
        return run(sys.argv[1:])
    except Refused as error:
        print(f"rate_curves: {error}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    sys.exit(main())
