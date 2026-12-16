"""The short-call plan. Compare every planned arm and call with the recorded outcomes."""
import csv

CHANNELS = {"awgn": (-12, -6, 0, 10), "good": (-8, 0, 10), "moderate": (0, 10), "poor": (10,)}
CONTENTION = ("crossed", "two_callers", "two_calls", "shared_hash")
MESSAGE, TRANSFER = 256, 4096
FULL, SHORT = (0, 0), (1, 1)
HEADER = "file_bytes,cell,start,count,arms,calls".split(",")
MAX_SEED = (1 << 64) - 1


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


def unsigned(text):
    if not text.isascii() or not text.isdecimal():
        raise ValueError(f"expected unsigned integer, got {text!r}")
    return int(text)


def check(source, rows):
    """Consume an independent plan once. Never infer a planned seed from surviving rows."""
    pending = {(r.file_bytes, r.cell, r.seed, (r.caller_short, r.callee_short), r.call)
               for r in rows}
    if len(pending) != len(rows):
        raise ValueError("duplicate outcome")
    reader = csv.reader(source, strict=True)
    try:
        if next(reader, None) != HEADER:
            raise ValueError("wrong header")
        seeds = set()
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
    except (ValueError, csv.Error) as error:
        raise ValueError(f"manifest line {reader.line_num}: {error}") from error
