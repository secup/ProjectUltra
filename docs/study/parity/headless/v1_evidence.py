"""Reconstruct the pinned v1 transmitter's physical measurements from CSV.

The synchronous encoder can change coding on a lone frame. The playout
report covers the whole key-down, including training and guard samples.
The ledger repeats that span for each member. Never add the span per row.
"""

import csv
from dataclasses import dataclass
from itertools import groupby
import math

HZ = 48000
LEVELS = "station queued samples raw_peak gain played".split()
DATA = """station key_down queued samples frame_start frame_end completed member members seq
waveform modulation rate codewords symbol_samples coded_bits_per_symbol air_bits
info_bits capacity_bytes data_samples raw_bps block_bps session_rate pad compact""".split()
BITS = {"R1/4": 162, "R1/2": 324, "R2/3": 432, "R3/4": 486, "R5/6": 540}
# Rates no v1 station chooses. A caller that takes noise for its tone answer can enter a session at
# one. v1 sizes its OFDM frames there as R1/2, its MC-DPSK frames at the rate's own fraction.
UNLISTED = {"R1/3": 216, "R7/8": 567}
RATES = "R1/4 R1/3 R1/2 R2/3 R3/4 R5/6 R7/8".split()
OFDM = {"BPSK": 1, "QPSK": 2, "8PSK": 3, "16QAM": 4, "32QAM": 5, "64QAM": 6}
# Each band's OFDM: name, samples of a symbol with its prefix, carriers.
BANDS = {"wide": ("OFDM-CHIRP", 1024 + 96, 59), "narrow": ("OFDM-NARROW", 2048 + 192, 21)}
MC = {"DBPSK": 8, "DQPSK": 16, "D8PSK": 24, "16FSK": 4, "16FSK-F": 4}


@dataclass(frozen=True)
class Ledger:
    turns: int
    members: int
    pads: int
    capacity: int
    modes: tuple
    incomplete: int


def require(ok, detail):
    if not ok:
        raise ValueError(detail)


def records(path, fields):
    with path.open(encoding="utf-8", newline="") as source:
        rows = csv.reader(source, strict=True)
        require(next(rows, []) == fields, "wrong v1 schema")
        for row in rows:
            require(len(row) == len(fields), "malformed v1 evidence")
            yield dict(zip(fields, row))


def number(row, field, minimum=0):
    value = int(row[field])
    require(value >= minimum and str(value) == row[field], field)
    return value


def flag(row, field):
    require(row[field] in ("0", "1"), field)
    return row[field] == "1"


def grid(modulation, rate):
    dense = rate not in ("R1/2", "R2/3", "R3/4")
    if rate == "R3/4" and modulation in ("32QAM", "64QAM"):
        dense = True
    return 5 if dense else 8


def geometry(row, band):
    """Check the actual member against its band's v1 profile at c683e31b."""
    rate, session = row["rate"], row["session_rate"]
    require(rate in RATES and session in RATES, "unsupported v1 coding")
    n = number(row, "codewords", 1)
    require(n <= 16, "oversize codeword count")
    mod = row["modulation"]
    compact, pad = flag(row, "compact"), flag(row, "pad")
    ofdm, prefixed_symbol, carriers = BANDS[band]
    block_bits = BITS.get(rate) or (BITS["R1/2"] if row["waveform"] == ofdm else UNLISTED[rate])
    coded, nominal = 648 * n, block_bits * n
    if row["waveform"] == ofdm:
        require(mod in OFDM and not (pad and compact), "wrong OFDM mode")
        if rate != session:
            require(band == "wide" and compact and number(row, "members") == 1 and RATES.index(rate) < RATES.index(session)
                    and grid(mod, rate) == grid(mod, session), "unexpected lone code")
        symbol = prefixed_symbol
        width = carriers * OFDM[mod]
        per_symbol = (carriers - math.ceil(carriers / grid(mod, rate))) * OFDM[mod]
        info = n * (block_bits // 8)
        capacity = 0 if pad else info - (8 if compact else 19)
    else:
        # A session called at 500 Hz is OFDM on every rung.
        require(band == "wide" and row["waveform"] == "MC-DPSK" and mod in MC and session == rate and
                compact and not pad, "wrong MC mode")
        symbol = 1024
        width = per_symbol = MC[mod]
        # FAST shortens the same information block to whole octets.
        if mod == "16FSK-F":
            coded = ((coded + 15) // 16) * 8
        info = nominal // 8 - 4
        capacity = min(255, info - 4)
    samples = math.ceil(coded / per_symbol) * symbol
    for key, expected in (("symbol_samples", symbol), ("coded_bits_per_symbol", width),
                          ("air_bits", coded), ("info_bits", 8*info),
                          ("capacity_bytes", capacity), ("data_samples", samples)):
        require(number(row, key) == expected, key)
    raw = HZ * width * nominal / (symbol * coded)
    block = HZ * 8 * info / samples
    for key, expected in (("raw_bps", raw), ("block_bps", block)):
        require(math.isclose(float(row[key]), expected, rel_tol=1e-12), key)
    return (row["waveform"], mod, rate, n, raw, block)


def session_band(row, band, received):
    """The band whose profiles the row's session uses. v1 can take noise for its call's tone answer,
    and at 500 Hz it enters whatever session that names, a wideband one too. Its peer is in no such
    session, so it receives nothing."""
    if band == "wide" or row["waveform"] == BANDS[band][0]:
        return band
    require(not received, "a receipt in another band's mode")
    return "wide"


def ledger(folder, elapsed, received, band):
    """received: the peer's matching receipt by the cutoff, confirmed or not."""
    levels = {"A": [], "B": []}
    for row in records(folder / "levels.csv", LEVELS):
        who = row["station"]
        require(who in levels, "level station")
        peak, gain = float(row["raw_peak"]), float(row["gain"])
        require(peak > 0 and gain > 0 and math.isclose(peak * gain, 0.5, rel_tol=1e-12),
                "v1 peak normalization")
        played = flag(row, "played")
        queue = levels[who]
        queued, length = number(row, "queued"), number(row, "samples", 1)
        if queue:
            require(queued >= queue[-1][0] and (not played or queue[-1][2]), "playout order")
        queue.append((queued, length, played))

    last = {"A": -1, "B": -1}
    played_until = {"A": 0, "B": 0}
    modes = set()
    session = {}  # each station's: one a call
    turns = members = pads = capacity = incomplete = 0
    rows = records(folder / "v1_data.csv", DATA)
    for (who, key), group in groupby(rows, lambda r: (r["station"], number(r, "key_down"))):
        require(who in levels and last[who] < key < len(levels[who]), "unknown or repeated key")
        last[who] = key
        queued, length, played = levels[who][key]
        frames = list(group)
        first = frames[0]
        start, end = number(first, "frame_start", -1), number(first, "frame_end", -1)
        if played:
            require(start >= queued and end - start == length, "key span")
            require(start >= played_until[who], "overlapping v1 DATA transmissions")
            played_until[who] = end
        else:
            require(start == end == -1, "key span")
        complete = played and end <= elapsed
        data_samples = 0
        for i, row in enumerate(frames):
            require(number(row, "queued") == queued and number(row, "samples") == length
                    and number(row, "frame_start", -1) == start and number(row, "frame_end", -1) == end
                    and flag(row, "completed") == complete, "playout mismatch")
            require(number(row, "member") == i and number(row, "members") == len(frames)
                    and number(row, "seq") < 65536, "member order")
            used = session_band(row, band, received)
            require(session.setdefault(who, used) == used, "a session in two bands")
            require(not received or row["session_rate"] in BITS, "a receipt at a rate v1 does not use")
            profile = geometry(row, used)
            data_samples += number(row, "data_samples")
            if who == "A" and complete:
                members += 1
                pads += int(flag(row, "pad"))
                capacity += number(row, "capacity_bytes")
                modes.add(profile)
        require(data_samples <= length, "too many symbols in v1 transmission")
        if who == "A":
            turns += int(complete)
            incomplete += int(not complete)
    require(not received or capacity > 0, "a receipt without completed v1 DATA")
    return Ledger(turns, members, pads, capacity, tuple(sorted(modes)), incomplete)
