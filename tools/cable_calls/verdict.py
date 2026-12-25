"""What must hold of the calls two stations made, judged on the lines they told."""

import dataclasses
import re
import statistics

# How a placed call or one that came in may end, in the window's own words.
ENDS = ("the call with .* ended", ".* did not take the call",
        ".* called at the same time: its call is answered first",
        ".* was not called: another call was under way")
# Every other line of a call where nothing is wrong.
EXPECTED = ("notice (calling|connected to) .*", "call .*", "power .*", "keyed", "released",
            "item [0-9]+ (queued|sending|delivered) ?", "received .*", "clock .*",
            *("notice " + end for end in ENDS))
# After an abort, the other station loses what was on its way.
CUT_SHORT = ("notice what .* was sending did not arrive whole: "
             "nothing more was heard from the other station",
             "item [0-9]+ failed (nothing more was heard from the other station"
             "|the station stopped before the other one confirmed it)")

# A gap of two periods between two calls of the card's callback: worth a line, no fault by itself.
LONG_GAP_MS = 20.0
# A station left on for a week may not grow by more than 1 GB.
MOST_GROWTH_PER_HOUR = 1e9 / (7 * 24)
LEAST_READINGS = 8


@dataclasses.dataclass
class Sent:
    """One item on its way, and what the two stations told while it was."""
    line: str  # what the receiver tells of it whole: "received FROM NAME HEX"
    by_sender: list
    by_receiver: list
    # Which station was stopped in mid call, if one was: "sender" or "receiver".
    stopped: str = ""


def is_one_of(line, patterns):
    return any(re.fullmatch(pattern, line) for pattern in patterns)


def ends(lines):
    return sum(is_one_of(line, ["notice " + end for end in ENDS]) for line in lines)


def faults_of(sent):
    """Every way the call broke a promise, in words; empty when it kept all."""
    faults = []
    received = [line for line in sent.by_receiver if line.startswith("received ")]
    if [line for line in received if line != sent.line]:
        faults.append("content arrived that was not sent so")
    if received.count(sent.line) > 1:
        faults.append("the item arrived more than once")
    acknowledged = any(re.fullmatch("item [0-9]+ delivered ?", line) for line in sent.by_sender)
    if acknowledged and sent.line not in received:
        faults.append("the sender was told it arrived, and it did not")
    if not sent.stopped and not (acknowledged and sent.line in received):
        faults.append("the item did not arrive whole and acknowledged")
    for side, lines in (("sender", sent.by_sender), ("receiver", sent.by_receiver)):
        if side != sent.stopped and ends(lines) != 1:
            faults.append(f"the {side} told {ends(lines)} ends of the call")
        allowed = EXPECTED + (CUT_SHORT if sent.stopped else ())
        faults += [f"the {side} told: {line[:120]}" for line in lines
                   if not is_one_of(line, allowed)]
    return faults


@dataclasses.dataclass
class Growth:
    readings: int
    per_hour: float  # bytes, and its standard error
    error: float

    def too_much(self):
        """More than a station may grow by, and not by chance."""
        return self.per_hour - 3.0 * self.error > MOST_GROWTH_PER_HOUR


def growth_of(readings):
    """The line through (seconds, bytes) by least squares; none from too few."""
    if len(readings) < LEAST_READINGS:
        return None
    times, sizes = zip(*readings)
    middle = statistics.fmean(times)
    spread = sum((t - middle) ** 2 for t in times)
    slope, start = statistics.linear_regression(times, sizes)
    left = sum((y - start - slope * t) ** 2 for t, y in readings)
    error = (left / (len(readings) - 2) / spread) ** 0.5
    return Growth(len(readings), 3600.0 * slope, 3600.0 * error)
