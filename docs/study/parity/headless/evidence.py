"""Read one headless call and reconstruct credit from the endpoint sample clocks.

Use a planned Case, never the run's own labels, to pair generations. The sender's
transfer interval matches the original goodput gate: from its connection, or from its
first DATA when that goes out before the connection. A later application receipt
extends the dial-to-verdict interval only. Neither interval measures hangup.
"""

import csv
from dataclasses import dataclass, replace
import math
import os
import re
import stat
from typing import Optional

from v1_evidence import Ledger, ledger

HZ = 48_000
HEADER = """generation kind bytes seed band fading snr_db dial_hz if_filter costs limit caller_up
peer_up caller_down peer_down confirmed received caller_failed peer_failed
confirmations receipts matches elapsed timeout delivered filter_outside_a
filter_outside_b first_data""".split()


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def regular(path, directory=False):
    info = path.lstat()
    linked = os.name == "nt" and info.st_file_attributes & stat.FILE_ATTRIBUTE_REPARSE_POINT
    check = stat.S_ISDIR if directory else stat.S_ISREG
    require(not linked and check(info.st_mode), f"unexpected file type: {path}")


def one_filter(text):
    """LOW/HIGH[/SKIRT[/TILT]] the simulator can design, spelled the one way: cells are keyed by
    the text, so each value is written shortest and a default at the end is left out."""
    parts = text.split("/")
    if not 2 <= len(parts) <= 4 or not all(re.fullmatch(r"-?\d+(\.\d+)?", p) for p in parts):
        return False
    values = [float(p) for p in parts]
    if any(p != f"{v + 0.0:.15g}" for p, v in zip(parts, values)):
        return False
    default = (100, 0)  # sim::IfFilterConfig's skirt and tilt
    if len(parts) > 2 and values[-1] == default[len(parts) - 3]:
        return False
    low, high, skirt, tilt = values + list(default[len(parts) - 2:])
    # Under a skirt of about 5.3 Hz the designer's length passes its cap; no radio's is that steep.
    return (skirt >= 10 and low > skirt / 2 and high - low > skirt and
            high + skirt / 2 < HZ / 2 and abs(tilt) <= 12)


# Independent physical figures for each band's fixed geometry. OFDM: every
# carrier counted, one symbol with its prefix. The robust modems carry 480
# information bits a frame: spread's 160 or 80 blocks of 16 slots, DQPSK's 121
# symbols, wideband only. Each OFDM member has 2592 cells. Each frame spends
# ten bytes on the DATA header and CRC before carrying any stream bytes. The
# channel is as wide as the band's OFDM. Its spread is narrower on either band.
@dataclass(frozen=True)
class Air:
    occupied_hz: float
    raw: tuple  # bit/s per rung, zero for one the band lacks
    members: tuple  # the most in one burst of 19 seconds, per rung

    def shannon(self, snr_db):
        return self.occupied_hz * math.log2(1 + 10 ** (snr_db / 10) * 3000 / self.occupied_hz)


BITS = (1/2, 1, 4/3, 3/2, 2, 8/3, 3, 10/3, 4, 9/2)
CAPACITY = (50, 50, 50) + tuple(int(2592 * b / 8) - 10 for b in BITS)
AIR = {
    "wide": Air(59 * HZ / 1024,
                (480 * HZ / (160 * 16 * 8 * 24), 480 * HZ / (80 * 16 * 8 * 24),
                 480 * HZ / (121 * 1024)) + tuple(59 * HZ / 1152 * b for b in BITS),
                (1, 3, 6) + (13,) * 10),
    "narrow": Air(21 * HZ / 2048,
                  (480 * HZ / (160 * 16 * 2 * 128), 480 * HZ / (80 * 16 * 2 * 128), 0.0) +
                  tuple(21 * HZ / 2240 * b for b in BITS),
                  (1, 2, 0) + (2,) * 10),
}


@dataclass(frozen=True)
class Case:
    kind: str
    size: int
    seed: int
    band: str
    fading: str
    snr_db: float
    dial_hz: float
    if_filter: str  # LOW/HIGH[/SKIRT[/TILT]] in Hz and dB, or none: both radios receive through it
    costs: str  # what v2's own computing takes
    limit: int  # samples

    def __post_init__(self):
        require(self.kind in ("message", "status", "file", "log"), "unknown item")
        require(0 < self.size <= (2**24 - 28 if self.is_file else 256), "size")
        require(0 < self.seed < 2**64 and not 54201 <= self.seed <= 55400, "seed")
        require(self.band in AIR, "band")
        require(self.fading in ("awgn", "good", "moderate", "poor"), "fading")
        require(-30 <= self.snr_db <= 40 and abs(self.dial_hz) <= 100, "channel")
        require(self.if_filter == "none" or one_filter(self.if_filter), "IF filter")
        require(self.costs in ("slowest", "free"), "costs")
        require(0 < self.limit <= 86400 * HZ and self.limit % HZ == 0, "cutoff")

    @property
    def air(self):
        return AIR[self.band]

    @property
    def is_file(self):
        return self.kind in ("file", "log")


@dataclass(frozen=True)
class Result:
    delivered: bool
    timeout: bool
    elapsed_s: float
    connect_s: Optional[float]
    transfer_s: Optional[float]
    transfer_bps: Optional[float]
    dial_bps: float
    received: bool  # matching application receipt by the cutoff, even without confirmation
    early: bool = False  # DATA went out before the caller connected, or without it connecting
    v1: Optional[Ledger] = None


@dataclass(frozen=True)
class Setup:
    mode: str
    fallback: bool
    stream_bytes: int
    picked: int
    first_sent: int
    bursts: tuple
    members: tuple
    capacity: int
    shannon_bps: float
    raw_bps: tuple
    # Application bytes saved after charging the original length. No setup, no reading.
    saved_bytes: Optional[int]


RUNGS = tuple(range(1, 14))
# How a caller connected. A first burst is DATA behind the answer signature: its answer connects
# the caller, or frame 3 asks and frame 4 answers, or a full Connect follows. Both send the same
# stream again.
FALLBACKS = ("fallback", "burst-fallback")
EARLY = ("burst", "burst-short", "burst-fallback")
PREFIXED = ("short",) + EARLY  # the stream begins with the caller's 18-byte identity
MODES = ("none", "full", "fallback") + PREFIXED
SETUP = ("seed kind bytes band policy costs setup fallback stream_bytes picked_rung "
         "first_sent_rung").split() + [f"bursts_r{r}" for r in RUNGS]
SETUP += ["occupied_hz", "shannon_bps", "capacity_bytes"]
SETUP += [f"members_r{r}" for r in RUNGS] + [f"raw_bps_r{r}" for r in RUNGS]


def raw_rates(row, members, counts, air):
    raw = []
    for r, n, turns, rate, most in zip(RUNGS, members, counts, air.raw, air.members):
        require(turns <= n <= most * turns, "wrong member count")
        field = row[f"raw_bps_r{r}"]
        if n:
            require(math.isclose(float(field), rate, rel_tol=1e-12), "raw bound")
        else:
            require(field == "", "rate without completed DATA")
        raw.append(rate if n else None)
    return tuple(raw)


def setup(row, case, result):
    def number(field):
        value = int(row[field])
        require(value >= 0 and str(value) == row[field], field)
        return value

    require((number("seed"), row["kind"], number("bytes")) ==
            (case.seed, case.kind, case.size), "mismatched setup record")
    require(row["band"] == case.band, "wrong band in the setup record")
    require(row["policy"] == "provisional", "wrong adaptive policy")
    require(row["costs"] == case.costs, "wrong station costs")
    mode = row["setup"]
    require(mode in MODES, "setup mode")
    fallback = number("fallback")
    require(fallback in (0, 1), "fallback flag")
    stream = number("stream_bytes")
    picked = number("picked_rung")
    sent = number("first_sent_rung")
    counts = tuple(number(f"bursts_r{r}") for r in RUNGS)
    saved = None
    if result.connect_s is None:
        # A failed fallback can transmit Connect without making a connection.
        require(mode == "none" and not (picked or stream) and
                bool(sent) == any(counts) == result.early,
                "DATA or setup without a connected caller")
    else:
        require(mode != "none" and fallback == int(mode in FALLBACKS), "setup conflict")
        require((mode in EARLY) == result.early, "first burst disagrees with setup")
        require(picked in RUNGS and case.air.members[picked - 1],
                "missing or invalid negotiated rung")
        # One 8-byte item header, a 20-byte metadata item for sample.bin,
        # and the 18-byte caller identity on a short handshake or after a first burst.
        payload = stream - 8 - (20 if case.is_file else 0) - (18 if mode in PREFIXED else 0)
        require(0 < stream <= 2**24 and (payload == case.size or 4 < payload < case.size),
                "impossible stream length")
        saved = case.size - payload
    require(sent in (0,) + RUNGS and bool(sent) == any(counts), "first DATA rung")
    require(not sent or counts[sent - 1] > 0, "missing first DATA turn")
    bound = case.air.shannon(case.snr_db)
    require(float(row["occupied_hz"]) == case.air.occupied_hz and
            math.isclose(float(row["shannon_bps"]), bound, rel_tol=1e-12), "channel bound")
    members = tuple(number(f"members_r{r}") for r in RUNGS)
    raw = raw_rates(row, members, counts, case.air)
    capacity = sum(n * size for n, size in zip(members, CAPACITY))
    require(number("capacity_bytes") == capacity, "capacity disagrees with frames")
    if result.received:
        require(sent, "receipt without a DATA turn")
        missed = 0
        if mode == "burst-short":
            # Frame 4 answers a caller whose first burst was not read: none of its members carried
            # anything. It had at least those its rung's other bursts cannot hold.
            others = case.air.members[sent - 1] * (counts[sent - 1] - 1)
            missed = max(1, members[sent - 1] - others) * CAPACITY[sent - 1]
        require(stream <= capacity - missed, "received stream exceeds completed DATA")
    if result.delivered:
        rate = 8 * stream / result.elapsed_s
        require(rate <= bound and rate <= max(r for r in raw if r), "impossible stream rate")
    return Setup(mode, bool(fallback), stream, picked, sent, counts, members,
                 capacity, bound, raw, saved)


def endpoint(number, limit, side, event, count, early):
    def observed(key):
        stamp = number(key)
        require(stamp >= -1, key)
        return stamp if 0 <= stamp <= limit else None

    up, down = observed(side + "_up"), observed(side + "_down")
    success, failure = observed(event), observed(side + "_failed")
    # A card may have emitted one event beyond the cutoff. Keep its count,
    # while refusing to let a future timestamp establish delivery.
    require(number(count) == int(number(event) >= 0), count)
    if success is not None:
        require(up is not None and failure is None and
                (up < success or (early and up == success)), event)
        require(down is None or down < up or down >= success, "disconnected")
    return up, down, success, failure


def check(row, generation, case):
    require(generation in ("v1", "v2") and row["generation"] == generation, "generation")
    require((row["kind"], row["band"], row["fading"], row["if_filter"]) ==
            (case.kind, case.band, case.fading, case.if_filter), "scene")
    for field, value in (("snr_db", case.snr_db), ("dial_hz", case.dial_hz)):
        measured = float(row[field])
        require(math.isfinite(measured) and measured == value, field)
    # Only v2 computes at a cost. Its two records must name the same one.
    require(row["costs"] == (case.costs if generation == "v2" else "none"),
            "wrong station costs in the call record")

    def number(key):
        text = row[key]
        n = int(text)
        require(text == str(n), key)
        return n

    require((number("seed"), number("bytes"), number("limit")) ==
            (case.seed, case.size, case.limit), "case does not match plan")
    for key in ("filter_outside_a", "filter_outside_b"):
        require(0 <= number(key) <= case.limit, "filter count")

    # The answer to a first burst connects the caller and can confirm its item at once.
    data, caller_up = number("first_data"), number("caller_up")
    require(-1 <= data <= case.limit and (generation == "v2" or data == -1), "first DATA")
    early = data >= 0 and not 0 <= caller_up <= data
    up, _, sent, fail = endpoint(number, case.limit, "caller", "confirmed", "confirmations", early)
    _, left, received, refused = endpoint(number, case.limit, "peer", "received", "receipts", early)
    require(number("matches") == int(received is not None), "receiver evidence")
    require(sent is None or received is not None, "unbacked confirmation")
    # A caller sends DATA once connected, or a v2 first burst before. Check even the last
    # callback's lookahead. A v1 application can receive after confirmation.
    receipt, confirmation = number("received"), number("confirmed")
    start = data if early else up
    if receipt >= 0:
        require(0 <= (data if early else caller_up) <= receipt,
                "receipt without caller setup")
        if generation == "v2":
            require(confirmation < 0 or receipt <= confirmation, "early v2 confirmation")
    delivered = sent is not None and received is not None
    caller = sent if sent is not None else fail
    peer = received if received is not None else refused
    if peer is None:
        peer = left
    if fail is not None and (up is None or fail < up):
        elapsed, timeout = fail, False
    elif caller is None or peer is None:
        elapsed, timeout = case.limit, True
    else:
        elapsed, timeout = max(caller, peer), False
    require(0 < elapsed == number("elapsed"), "wrong elapsed")
    require(number("timeout") == int(timeout), "wrong timeout")
    require(number("delivered") == int(delivered), "wrong delivery credit")
    transfer = (sent - start) / HZ if delivered else None
    return Result(delivered, timeout, elapsed / HZ, None if up is None else start / HZ,
                  transfer, 8 * case.size / transfer if delivered else None,
                  8 * case.size * HZ / elapsed if delivered else 0.0, received is not None, early)


def record(folder, name, fields):
    require(not (folder / (name + ".partial")).exists(), "unfinished record")
    with (folder / (name + ".csv")).open(encoding="utf-8", newline="") as source:
        header, data = csv.reader(source, strict=True)
    require(header == fields and len(data) == len(header), "wrong schema")
    return dict(zip(header, data))


def read(folder, generation, case):
    return check(record(folder, "call", HEADER), generation, case)


def read_pair(first, second, case):
    require(not any((first / name).exists() for name in ("v2.csv", "v2.partial")),
            "v2 evidence in baseline")
    require(not any((second / name).exists() for name in ("v1_data.csv", "levels.csv")),
            "v1 evidence in candidate")
    baseline = read(first, "v1", case)
    air = ledger(first, round(baseline.elapsed_s * HZ), baseline.delivered,
                 case.band)
    baseline = replace(baseline, v1=air)
    candidate = read(second, "v2", case)
    return baseline, candidate, setup(record(second, "v2", SETUP), case, candidate)
