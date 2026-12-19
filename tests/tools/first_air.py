"""Opening DATA credit on a checked A-to-B station timeline."""

import re

from paired_calls import require, rows


MAX_SLOTS = 16  # link::kMaxWindow
# write_timeline.cpp. Both waveforms open ACK turn 1 in the initial ARQ epoch.
DETAIL = re.compile(
    r"turn=1 epoch=0"
    r"(?: slot=([0-9]+) seq=([0-9]+) bytes=([0-9]+)\.\.([0-9]+)"
    r" accepted=([01])(?: callsign=([0-9]+\.\.[0-9]+))?)?"
    r"(?: deaf=(A|B|AB))?(?: clipped=(?:A|B|AB))?")


def _members(path, rung):
    """One row per slot, coalescing splits at radio gate and clipping edges."""
    end = previous = None
    tail = False
    for row in rows(path):
        use = row["category"]
        if row["kind"] != "DATA" or use == "late":
            if end is not None:
                break
            continue
        start, stop = int(row["start"]), int(row["end"])
        require(row["station"] == "A" and rung and row["rung"] == rung and
                0 <= start < stop and (end is None or start == end),
                path.name + " invalid first DATA slice")
        end = stop
        match = DETAIL.fullmatch(row["detail"])
        require(match, path.name + " invalid first DATA detail")
        slot, seq, lo, hi, accepted, callsign, deaf = match.groups()
        require((slot is None) == (use == "data_head"), path.name + " invalid DATA member")
        if use == "data_head":
            tail = previous is not None
            continue
        # A duplicate requires a prior ACK. Copies in this burst have none.
        require(not tail and use in ("lost", "deaf", "useful", "redundant", "refused") and
                (accepted == "1") == (use == "useful"), path.name + " invalid DATA credit")
        if use in ("lost", "deaf"):
            require((use == "deaf") == (deaf in ("B", "AB")), path.name + " wrong deaf side")
            use = "lost"
        member = (int(slot), int(seq), int(lo), int(hi), use, callsign)
        if member == previous:
            continue
        expected = 0 if previous is None else previous[0] + 1
        require(member[0] == expected < MAX_SLOTS, path.name + " missing or inconsistent DATA slot")
        previous = member
        yield member
    require(bool(rung) == (previous is not None), path.name + " missing first DATA evidence")


def opening(path, call):
    """After window_study.check_evidence, did any opening slot earn credit?

    None means no completed DATA. Credit may reflect a later adoption and
    proves neither an immediate ACK nor successful delivery of the call.
    """
    record = call.record
    size = int(record["stream_bytes"])
    prefix = 18 if record["short_done"] == "1" else 0
    decoded = set()
    credited = None
    for slot, seq, lo, hi, use, callsign in _members(path, record["first_sent_rung"]):
        require(0 <= lo < hi <= size, path.name + " invalid stream interval")
        if slot == 0:
            credited = False
            width = hi
            pieces = (size + width - 1) // width
        # Fresh ArqSender::nextBurst repeats due pieces oldest first.
        require(seq == slot % pieces and lo == seq * width and hi == min(lo + width, size),
                path.name + " inconsistent opening piece")
        expected = f"{lo}..{min(hi, prefix)}" if lo < prefix else None
        require(callsign == expected, path.name + " inconsistent callsign interval")
        if use == "useful":
            # member_outcomes.cpp keeps the first decoded copy for adoption.
            require(seq not in decoded, path.name + " credit on a later decoded copy")
            credited = True
        if use in ("useful", "redundant"):
            decoded.add(seq)
    return credited
