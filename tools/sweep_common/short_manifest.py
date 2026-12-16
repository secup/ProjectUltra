"""The short-call plan. Compare every planned arm and call with the recorded outcomes."""
import csv
from collections import defaultdict

CHANNELS = {"awgn": (-12, -6, 0, 10), "good": (-8, 0, 10), "moderate": (0, 10), "poor": (10,)}
CONTENTION = ("crossed", "two_callers", "two_calls", "shared_hash")
MESSAGE, TRANSFER = 256, 4096
FULL, SHORT = (0, 0), (1, 1)
HEADER = "file_bytes,cell,start,count,arms,calls".split(",")
MAX_SEED = (1 << 64) - 1
# Four validation ranges, exclusive ends. A refit is a separate decision.
MESSAGES = {"messages": (1_080_000, 1_082_000), "after_gap": (1_084_000, 1_086_000)}
TRANSFERS = {"bursts": (1_086_000, 1_088_000), "after_margin": (1_089_000, 1_091_000)}


def grid():
    """Cell label to physical settings and experimental arm, in the study's vocabulary."""
    points = {}
    for ch, levels in CHANNELS.items():
        for snr in levels:
            name = f"{ch}_{snr}".replace("-", "m")
            points[name] = (ch, snr, 0, 0, "ptt", "none", SHORT)
    for ch in ("awgn", "good"):
        points[f"vox_{ch}_0"] = (ch, 0, 0, 0, "vox", "none", SHORT)
    for ch in ("awgn", "good"):
        points[f"dial_{ch}_0"] = (ch, 0, 7.3, 100, "ptt", "none", SHORT)
    for x, y in ((1, 0), (0, 1)):
        points[f"mixed{x}{y}_awgn_0"] = ("awgn", 0, 0, 0, "ptt", "none", (x, y))
    for mode in CONTENTION:
        name = mode.replace("_", "")
        for ch in ("awgn", "good"):
            points[f"{name}_{ch}_0"] = (ch, 0, 0, 0, "ptt", mode, SHORT)
    return points


GRID = grid()
PRIMARY = {name for name, setting in GRID.items() if setting[-2] == "none"}
CODE_CELLS = tuple(c for c in GRID if c in PRIMARY and GRID[c][-1] == SHORT)


def layout(size, cell):
    """A top-up has only one arm. A contention trial has two calls in each arm."""
    name = cell.removeprefix("topup_")
    if name not in GRID or size not in (MESSAGE, TRANSFER):
        raise ValueError(f"{cell}: unknown cell or size")
    if name != cell:
        if size != MESSAGE or name not in CODE_CELLS:
            raise ValueError(f"{cell}: unexpected top-up cell")
        return (SHORT,), 1
    if size == TRANSFER and name not in CODE_CELLS:
        raise ValueError(f"{cell}: unexpected transfer cell")
    return (FULL, GRID[name][-1]), 1 if name in PRIMARY else 2


def arm(r):
    return r.caller_short, r.callee_short


def point(r):
    return r.channel, r.snr_db, r.dial_hz, r.clock_ppm, r.keying, r.contention


def validate(r):
    cell = r.cell.removeprefix("topup_")
    arms, calls = layout(r.file_bytes, r.cell)
    if point(r) != GRID[cell][:-1] or arm(r) not in arms:
        raise ValueError(f"{r.cell}: unexpected settings or arm")
    if r.call >= calls:
        raise ValueError(f"{r.cell}: unexpected call")


def top_up(r):
    return r.cell.startswith("topup_")


def paired(rows):
    """Group by cell then whole seed, retaining each call's full and experimental arms."""
    groups = defaultdict(dict)
    for r in rows:
        groups[r.cell, r.seed, r.call][arm(r)] = r
    cells = {}
    for (cell, seed, call), pair in groups.items():
        other = GRID[cell][-1]
        if pair.keys() != {FULL, other}:
            raise ValueError(f"{cell} seed {seed} call {call}: expected full and experiment")
        calls = cells.setdefault(cell, {}).setdefault(seed, [])
        if call != len(calls):
            raise ValueError(f"{cell} seed {seed}: missing first call")
        calls.append((pair[FULL], pair[other]))
    for cell, runs in cells.items():
        for seed, calls in runs.items():
            needed = 1 if calls[0][0].contention == "none" else 2
            if len(calls) != needed:
                raise ValueError(f"{cell} seed {seed}: expected {needed} calls")
            # Each arm's two calls were on the same simulated air in one run.
            if needed == 2 and any(a.run != b.run for a, b in zip(calls[0], calls[1])):
                raise ValueError(f"{cell} seed {seed}: contention calls from different runs")
    return {cell: cells[cell] for cell in GRID if cell in cells}


def validation_phase(seed, size):
    """Match the planned stream before scoring. Fixtures outside the study have no phase."""
    for ranges, required in ((MESSAGES, MESSAGE), (TRANSFERS, TRANSFER)):
        for phase, (start, stop) in ranges.items():
            if start <= seed < stop:
                if size != required:
                    raise ValueError(f"seed {seed}: wrong file size for phase {phase}")
                return phase
    if 1_000_000 <= seed < 1_100_000:
        raise ValueError(f"seed {seed}: not a Q3 to Q5 validation stream")
    return None


def bootstrap_fits(phase, state):
    # Q4 uses one interval per grid cell plus the primary. Q5 uses one per channel.
    n = len(GRID) + 1 if phase in MESSAGES else len(CHANNELS)
    return 1_093_000 <= state <= 1_100_000 - n


def unsigned(text):
    if not text.isascii() or not text.isdecimal():
        raise ValueError(f"expected unsigned integer, got {text!r}")
    return int(text)


def check(source, rows):
    """Check all planned keys, then return their validation phase if registered."""
    pending = {(r.file_bytes, r.cell, r.seed, (r.caller_short, r.callee_short), r.call)
               for r in rows}
    if len(pending) != len(rows):
        raise ValueError("duplicate outcome")
    reader = csv.reader(source, strict=True)
    try:
        if next(reader, None) != HEADER:
            raise ValueError("wrong header")
        seeds = set()
        phases = set()
        for fields in reader:
            if len(fields) != len(HEADER):
                raise ValueError("wrong column count")
            size, cell, start, count, labels, calls = fields
            size, start, count = map(unsigned, (size, start, count))
            arms, n = layout(size, cell)
            if labels != "+".join(f"{a}{b}" for a, b in arms) or calls != str(n):
                raise ValueError(f"{cell}: wrong arms or calls")
            if not count or start + count - 1 > MAX_SEED:
                raise ValueError("invalid seed range")
            for seed in range(start, start + count):
                if seed in seeds:
                    raise ValueError(f"overlapping seed {seed}")
                seeds.add(seed)
                phases.add(validation_phase(seed, size))
                for arm in arms:
                    for call in range(n):
                        key = size, cell, seed, arm, call
                        if key not in pending:
                            raise ValueError(f"missing {cell} seed {seed} arm {arm} call {call}")
                        pending.remove(key)
        if not seeds:
            raise ValueError("empty plan")
        if pending:
            _, cell, seed, arm, call = min(pending)
            raise ValueError(f"unplanned {cell} seed {seed} arm {arm} call {call}")
        if len(phases) != 1:
            raise ValueError("mixed validation phases")
        return phases.pop()
    except (ValueError, csv.Error) as error:
        raise ValueError(f"manifest line {reader.line_num}: {error}") from error
