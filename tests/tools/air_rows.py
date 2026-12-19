"""Read the physical station slices emitted by transfer_sweep/write_timeline.cpp."""

from typing import NamedTuple

from paired_calls import CATEGORIES, require, rows, rung_code


SAMPLE_RATE = 48000  # The simulator's air clock, independent of either sound card.
FIELDS = ("start", "end", "station", "category", "kind", "rung", "detail")
DATA = frozenset(("data_head", "duplicate", "useful", "redundant", "refused", "deaf", "lost"))


class Slice(NamedTuple):
    start: int
    end: int
    station: str
    category: str
    kind: str
    rung: str
    detail: str


def sample(text):
    require(text.isascii() and text.isdecimal() and int(text) < 1 << 63,
            "expected a nonnegative SampleTime")
    return int(text)


def stations(category):
    # Either radio may be deaf during recovery without either being keyed.
    if category in ("listen", "turnaround", "dead", "close"):
        return ("",)
    if category == "both_keyed":
        return ("AB",)
    if category == "keying":
        return ("A", "B", "AB")
    return ("A", "B")


def reported(part):
    if part.category == "late":
        if part.kind not in ("control", "DATA", "ACK"):
            return False
    else:
        keys = {"control": "control", "ack": "ACK"}
        expected = "DATA" if part.category in DATA else keys.get(part.category, "")
        if part.kind != expected:
            return False
    if part.kind != "DATA":
        return not part.rung
    # The writer can describe an incomplete key without a burst record.
    if part.detail.split()[0] == "unreported":
        return part.category in ("data_head", "late") and not part.rung
    return rung_code(part.rung)


def slices(path):
    """Validate the observed partition. The sweep reader checks its final cutoff."""
    end = 0
    for row in rows(path):
        require(tuple(row) == FIELDS, path.name + " wrong timeline header")
        part = Slice(sample(row["start"]), sample(row["end"]), row["station"], row["category"],
                     row["kind"], row["rung"], row["detail"])
        require(part.start == end < part.end and part.category in CATEGORIES and
                part.station in stations(part.category) and part.detail.strip() and
                part.detail.isprintable() and reported(part),
                f"{path.name} invalid air slice at sample {end}")
        yield part
        end = part.end
    require(end > 0, path.name + " incomplete timeline")
