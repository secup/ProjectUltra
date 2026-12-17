"""Outcome files for rate_curves. A curve keeps one receiver setting across both data sets."""
import collections
import csv

HEADER = ("run,rung,geometry,channel,if_filter,dial_hz,pilot_spacing,advance,lock_error,prior,"
          "noise,tx,snr_db,seed,decoded,residual_read").split(",")
READINGS = ["bit_information", "carrier_snr_db", "chirp_snr_db"]
# One value per curve: its geometry, filter, dial and the receiver's settings.
SETTING = ("geometry", "if_filter", "dial_hz", "pilot_spacing", "advance", "lock_error", "prior",
           "noise")
CHANNELS = ("awgn", "good", "moderate", "poor")


class Refused(Exception):
    pass


Frame = collections.namedtuple("Frame", "channel snr seed decoded information carrier dial chirp")


def number(text):
    return float(text) if text != "" else None


def read_with_settings(paths):
    """Frames and their settings by rung/arm. Each curve has a single setting."""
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
    return curves, settings


def read(paths):
    """Frames for a fit, shift or other single-set analysis."""
    return read_with_settings(paths)[0]


def read_held(paths, fit_settings, source, target):
    """Compare each selected curve to its own fit. Two modems can have different geometries."""
    curves, settings = read_with_settings(paths)
    for name in (source, target):
        if name not in curves:
            raise Refused(f"no held-out frames for {name}")
        for field, fit, held in zip(SETTING, fit_settings[name], settings[name]):
            if fit != held:
                raise Refused(f"{name} {field} differs between fit {fit!r} and held-out {held!r}")
    return curves


def coverage(rows, fit, source, target):
    """The fit grids can differ in extent. Only their intersection is expected in both arms."""
    def grid(name):
        return {(f.channel, f.snr) for f in fit[name]}

    common = grid(source) & grid(target)
    for channel in CHANNELS:
        expected = {snr for c, snr in common if c == channel}
        seen = {snr for c, snr, *_ in rows if c == channel}
        missing = ", ".join(f"{snr:g}" for snr in sorted(expected - seen))
        detail = f", missing {missing} dB" if missing else ""
        yield f"- {channel}: {len(expected & seen)}/{len(expected)} points{detail}"
