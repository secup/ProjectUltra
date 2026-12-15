"""Score a complete burst_replay trajectory, with all arms on the same clock."""

from bisect import bisect_right
import csv
from dataclasses import dataclass, fields
import math
from pathlib import Path
from statistics import NormalDist
import sys
from tempfile import TemporaryDirectory


RUNGS = range(4, 14)  # phy::kOfdmDataRungs, in memberOdds order
WINDOW = 4  # rate::kOfdmWindowBursts
HZ = 48000  # the air clock
KEY = ("seed", "channel", "snr_db", "dial_hz", "bursts", "turn_samples")
FLAGS = ("anchor", "descriptor", "reported", "accepted", "service",
         "reread_attempted", "reread_accepted", "valid")
FIELDS = (*KEY, "burst", "air_start", "stream_digest", "rung", "slots", "payload_bytes",
          "anchor", "descriptor", "read_rung", "slot", *FLAGS[2:], "censored_cells",
          *(f"i{r}" for r in RUNGS), *(f"p{r}" for r in RUNGS), *(f"z{r}" for r in RUNGS))


def require(condition, message):
    if not condition:
        raise ValueError(message)


def number(text):
    value = float(text)
    require(math.isfinite(value), "nonfinite number")
    return value


def unsigned(text):
    require(text.isascii() and text.isdecimal(), "expected unsigned integer")
    return int(text)


def check_key(key):
    seed, channel, snr, dial, bursts, turn = key
    n = unsigned(seed)
    require(n < 2**64 and not 54201 <= n <= 55400, "invalid or reserved seed")
    family, _, qsb = channel.partition("/")
    require(family in ("awgn", "good", "moderate", "poor") and not channel.endswith("/") and
            qsb in ("", "qsb-3-60", "qsb-1.5-60", "qsb-6-60", "qsb-3-30", "qsb-3-120"),
            "unknown profile")
    require(-60 <= number(snr) <= 25 and abs(number(dial)) <= 100, "invalid radio")
    require(0 < unsigned(bursts) <= 2**24 and 0 < unsigned(turn) < 2**63, "invalid timing")


@dataclass(frozen=True)
class Slot:
    anchor: bool
    descriptor: bool
    reported: bool
    accepted: bool
    service: bool
    reread: bool
    rescued: bool
    p: tuple
    z: tuple


def parse_slot(row):
    require(all(row[k] in ("0", "1") for k in FLAGS), "invalid flag")
    anchor, desc, seen, accepted, service, tried, rescued, valid = (
        row[k] == "1" for k in FLAGS)
    require(desc <= anchor and seen <= anchor and accepted <= seen and
            service == (accepted and desc) and rescued <= tried <= seen and
            rescued <= accepted and valid <= (desc and seen), "inconsistent verdicts")
    require(row["read_rung"] == (row["rung"] if seen else ""), "wrong read rung")
    # One censorship decision per DATA cell (phy::kOfdmMemberCells).
    require(unsigned(row["censored_cells"]) <= (2592 if seen else 0), "excess censored cells")
    for r in RUNGS:
        info = row[f"i{r}"]
        require((not info and not valid) or (seen and info and 0 <= number(info) <= 1),
                "invalid information")
        require(bool(row[f"p{r}"]) == bool(row[f"z{r}"]) == valid, "incomplete prediction")
    p = tuple(number(row[f"p{r}"]) for r in RUNGS) if valid else ()
    z = tuple(number(row[f"z{r}"]) for r in RUNGS) if valid else ()
    require(all(0 <= v <= 1 for v in p), "probability out of range")
    for probability, logit in zip(p, z):
        tail = math.exp(-abs(logit))
        expected = (1 if logit >= 0 else tail) / (1 + tail)
        # The wide curve floor keeps z >= -458. If extended, account for
        # C++ exp(-z) overflowing before exp(z) rounds to zero.
        # Allow only rounding differences in exp and the equivalent logistic forms.
        require(math.isclose(probability, expected, rel_tol=1e-14), "inconsistent log odds")
    return Slot(anchor, desc, seen, accepted, service, tried, rescued, p, z)


def records(paths):
    for path in paths:
        with path.open(encoding="utf-8-sig", newline="") as stream:
            reader = csv.DictReader(stream, strict=True)
            require(tuple(reader.fieldnames or ()) == FIELDS, f"wrong header in {path}")
            for row in reader:
                require(None not in row and None not in row.values(), "bad column count")
                yield row
            require(reader.line_num > 1, f"empty input {path}")


def load(paths):
    key, slots = None, 0
    grid, payload, streams = {}, {}, {}
    for row in records(paths):
        settings = tuple(row[k] for k in KEY)
        if key is None:
            check_key(settings)
            key, slots = settings, unsigned(row["slots"])
        require(settings == key and unsigned(row["slots"]) == slots, "different schedules")
        b, r, i = (unsigned(row[k]) for k in ("burst", "rung", "slot"))
        require(b < int(key[4]) and r in RUNGS and i < slots, "outside schedule")
        require(unsigned(row["air_start"]) == b * int(key[5]), "wrong burst time")
        digest = unsigned(row["stream_digest"])
        require(digest < 2**64 and streams.setdefault(b, digest) == digest,
                "different channel streams")
        size = unsigned(row["payload_bytes"])
        require(payload.setdefault(r, size) == size and 0 < size * slots * int(key[4]) <= 2**24,
                "invalid payload capacity")
        require((b, r, i) not in grid, "duplicate slot")
        grid[b, r, i] = parse_slot(row)
    require(key and len(grid) == int(key[4]) * len(RUNGS) * slots, "incomplete schedule")
    arms = {r: [tuple(grid[b, r, i] for i in range(slots)) for b in range(int(key[4]))]
            for r in RUNGS}
    for arm in arms.values():
        for burst in arm:
            require(len({(s.anchor, s.descriptor) for s in burst}) == 1, "mixed acquisition")
    return key, arms, payload


def acquisition(arms):
    for r, arm in arms.items():
        lost = sum(not b[0].anchor for b in arm)
        missed = sum(b[0].anchor and not b[0].descriptor for b in arm)
        counts = [sum(getattr(s, name) for b in arm for s in b)
                  for name in ("reported", "accepted", "service", "reread", "rescued")]
        yield r, lost, missed, len(arm) * len(arm[0]), *counts


# Split the seed once, including every profile, level and source/target pair.
def split(seed):
    if 2001 <= seed <= 2600:
        return "training"
    if 2601 <= seed <= 3200:
        return "selection"
    if 3201 <= seed <= 3800:
        return "confirmation"
    return "smoke"


EDGES = (0, .1, .3, .7, .9, 1)  # rate calibration bins, last upper endpoint inclusive
Z = NormalDist().inv_cdf(.975)
CONFIDENCE = math.log(99)  # odds above 99:1, strictly beyond a 99% forecast


def wilson(hits, count):
    if not count:
        return "", ""
    p = hits / count
    centre = hits + Z**2 / 2
    radius = Z * math.sqrt(hits * (1 - p) + Z**2 / 4)
    scale = count + Z**2
    return (0 if not hits else (centre - radius) / scale,
            1 if hits == count else (centre + radius) / scale)


@dataclass
class Scores:
    count: int = 0
    hits: int = 0
    forecast: float = 0
    error: float = 0
    loss: float = 0
    misses: int = 0
    misses_loss: float = 0
    surprises: int = 0
    surprises_loss: float = 0

    def add(self, p, hit, loss):
        self.count += 1
        self.hits += hit
        self.forecast += p
        self.error += (p - hit)**2
        self.loss += loss
        require(math.isfinite(self.loss), "log loss overflow")

    def mean(self, value):
        return value / self.count if self.count else ""

    def merge(self, other):
        for field in fields(self):
            name = field.name
            setattr(self, name, getattr(self, name) + getattr(other, name))
        require(math.isfinite(self.loss), "pooled log loss overflow")


def score_pair(arm, targets, j, tails):
    scores = Scores()
    bins = [Scores() for _ in EDGES[1:]]
    for b, (burst, truth) in enumerate(zip(arm, targets)):
        for i, (slot, actual) in enumerate(zip(burst, truth)):
            if not slot.p:
                continue
            p, z, hit = slot.p[j], slot.z[j], actual.service
            # Softplus of the log odds against the outcome, stable at both tails.
            x = -z if hit else z
            loss = max(x, 0) + math.log1p(math.exp(-abs(x)))
            scores.add(p, hit, loss)
            bins[bisect_right(EDGES[1:-1], p)].add(p, hit, loss)
            if x > CONFIDENCE:
                tails.append((b, i, p, z, int(hit), loss))
                if hit:
                    scores.surprises += 1
                    scores.surprises_loss += loss
                else:
                    scores.misses += 1
                    scores.misses_loss += loss
    return scores, bins


ACQUISITION = ("rung", "lost_anchor", "lost_descriptor", "scheduled", "reported", "accepted",
               "service", "reread_attempted", "reread_accepted")
TAILS = (*KEY, "geometry", "split", "source", "target", "burst", "slot", "p", "z", "service", "loss")
CALIBRATION = ("source", "target", "scored", "unavailable", "successes", "mean_p",
               "observed_rate", "brier", "log_loss", "confident_misses", "confident_misses_loss",
               "surprise_decodes", "surprise_decodes_loss")
RELIABILITY = ("source", "target", "low", "high", "scored", "successes", "mean_p",
               "observed_rate", "low95", "high95")


def pairs(arms, key, writer):
    # Condition only on the source. A missing target acquisition has already
    # set every target service bit to zero.
    for source, arm in arms.items():
        total = len(arm) * len(arm[0])
        for j, target in enumerate(RUNGS):
            tails = []
            s, bins = score_pair(arm, arms[target], j, tails)
            writer.writerows((*key, "wide", split(int(key[0])), source, target, *t) for t in tails)
            yield source, target, total, s, bins


def summary_row(source, target, total, s):
    return (source, target, s.count, total - s.count, s.hits, s.mean(s.forecast),
            s.mean(s.hits), s.mean(s.error), s.mean(s.loss), s.misses, s.misses_loss,
            s.surprises, s.surprises_loss)


def bin_row(source, target, i, group):
    return (source, target, EDGES[i], EDGES[i + 1], group.count,
            group.hits, group.mean(group.forecast), group.mean(group.hits),
            *wilson(group.hits, group.count))


def estimate(burst):
    # Match OfdmController::weigh. Unreported, announced slots count as
    # zeros in the denominator. Reported slots with invalid evidence abstain.
    usable = [slot.p for slot in burst if slot.p]
    count = len(usable) + sum(not slot.reported for slot in burst)
    if not count or not burst[0].descriptor:
        return None
    result = dict.fromkeys(RUNGS, 0.0)
    for odds in usable:
        for r, p in zip(RUNGS, odds):
            result[r] += p
    return {r: result[r] / count for r in RUNGS}


def expected(history, payload, slots, seconds):
    rates = {}
    for r in RUNGS:
        full = slots * payload[r] / seconds
        accumulated = 0.0
        for prior in history:
            accumulated += prior[r]
        rates[r] = full * accumulated / len(history)
    return rates


def decisions(arms, payload, turn):
    seconds = turn / HZ
    for source, arm in arms.items():
        history, position = [], 0
        for b, burst in enumerate(arm):
            rates = {}
            current = estimate(burst)
            if current is not None:
                # Preserve the controller's array order for floating-point sums.
                if len(history) < WINDOW:
                    history.append(current)
                else:
                    history[position] = current
                position = (position + 1) % WINDOW
            if history and burst[0].descriptor:
                rates = expected(history, payload, len(burst), seconds)
            eligible = any(s.p for s in burst) and any(s.service for s in burst)
            # Freeze the rates before observing the first post-ACK service.
            following = {}
            if b + 1 < len(arm):
                for r in RUNGS:
                    following[r] = sum(s.service for s in arms[r][b + 1]) * payload[r] / seconds
            yield source, b, len(history), burst[0].descriptor, eligible, rates, following


def windows(arms, payload, turn):
    for source, b, n, desc, eligible, rates, following in decisions(arms, payload, turn):
        for r in RUNGS:
            yield (source, b, r, n, int(desc), int(eligible),
                   rates.get(source, ""), rates.get(r, ""), following.get(source, ""),
                   following.get(r, ""), following[r] - following[source] if following else "")


def write(path, key, columns, rows):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow((*KEY, "geometry", "split", *columns))
        writer.writerows((*key, "wide", split(int(key[0])), *row) for row in rows)


def report(paths, out):
    key, arms, payload = load(paths)
    require(not out.exists(), "output exists")
    with TemporaryDirectory(dir=out.parent) as tmp:
        folder = Path(tmp) / "report"
        folder.mkdir()
        write(folder / "acquisition.csv", key, ACQUISITION, acquisition(arms))
        summaries, reliability = [], []
        with (folder / "confident_errors.csv").open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(TAILS)
            for s, t, total, scores, bins in pairs(arms, key, writer):
                summaries.append(summary_row(s, t, total, scores))
                reliability.extend(bin_row(s, t, i, group) for i, group in enumerate(bins))
        write(folder / "calibration.csv", key, CALIBRATION, summaries)
        write(folder / "reliability.csv", key, RELIABILITY, reliability)
        write(folder / "windows.csv", key,
              ("source", "burst", "target", "n", "descriptor", "eligible", "expected_source_Bps",
               "expected_target_Bps", "next_source_Bps", "next_target_Bps", "next_delta_Bps"),
              windows(arms, payload, int(key[5])))
        folder.rename(out)


if __name__ == "__main__":
    if len(sys.argv) < 3:
        sys.exit("usage: score_replay.py NEW_DIRECTORY REPLAY.csv [REPLAY.csv ...]")
    try:
        report([Path(name) for name in sys.argv[2:]], Path(sys.argv[1]))
    except (OSError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"score_replay: {error}")
