"""Plan one validation phase of the short-call study. No simulator or file operations."""
import csv
import io
from collections import Counter, defaultdict, namedtuple

import short_manifest as manifest

Block = namedtuple("Block", "file_bytes cell start count")


def schedule(phase):
    return messages(phase) if phase in manifest.MESSAGES else transfers(phase)


def replay(phase, rows):
    """Drive the original planner with saved observations, independent of the supplied manifest."""
    remaining = defaultdict(list)
    for row in rows:
        remaining[row.seed].append(row)
    generator = schedule(phase)
    blocks = next(generator)
    while True:
        batch = []
        for block in blocks:
            for seed in range(block.start, block.start + block.count):
                batch.extend(remaining.pop(seed, ()))
        try:
            blocks = generator.send(batch)
        except StopIteration as done:
            if remaining:
                raise ValueError(f"seed {min(remaining)}: outcome after the planned stop")
            return done.value
        except ValueError as error:
            raise ValueError(f"{phase} schedule disagrees with outcomes: {error}") from error


def roster(blocks):
    """Record the independent plan before observing either arm."""
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(manifest.HEADER)
    for block in blocks:
        arms, calls = manifest.layout(block.file_bytes, block.cell)
        writer.writerow((*block, "+".join(f"{a}{b}" for a, b in arms), calls))
    return out.getvalue()


def command(block, arm, jobs, path):
    """Arguments to transfer_sweep, including the study horizon and both short settings."""
    if arm not in manifest.layout(block.file_bytes, block.cell)[0] or not 1 <= jobs <= 64:
        raise ValueError("unplanned arm or invalid number of jobs")
    cell = block.cell.removeprefix("topup_")
    channel, snr, dial, ppm, keying, scene, _ = manifest.GRID[cell]
    return ["--cell", block.cell, "--snr-db", str(snr), "--fading", channel,
            "--dial-hz", str(dial), "--clock-ppm", str(ppm), "--vox", str(int(keying == "vox")),
            "--file-bytes", str(block.file_bytes), "--timeout-s", str(manifest.TIMEOUT), "--contention", scene,
            "--short-attempts", f"{arm[0]},{arm[1]}", "--seed", str(block.start),
            "--seeds", str(block.count), "--jobs", str(jobs), "--outcomes", str(path)]


def checked(blocks):
    """Receive the outcomes of the batch just requested. A partial batch cannot steer a draw."""
    plan = roster(blocks)
    rows = yield tuple(blocks)
    manifest.check(io.StringIO(plan), rows)
    for row in rows:
        manifest.validate(row)
    return rows


def count_named(rows, counts, named):
    """Every short call contributes in table order, including both calls on a shared seed."""
    for row in sorted(rows, key=lambda r: (r.seed, r.call)):
        if manifest.arm(row) != manifest.SHORT:
            continue
        for frame, code, sent, decoded in ((3, row.f3_named, row.f3_sent, row.f3_decoded),
                                           (4, row.f4_named, row.f4_sent, row.f4_decoded)):
            if code == 224:
                counts[row.channel, frame].append(int(sent == 224 and decoded))
                if row.cell in manifest.CODE_CELLS:
                    named[row.cell, frame] += 1


def next_topup(counts, named):
    """Rank on the 20 main runs per cell. The first maximum wins in Q4 protocol order."""
    for channel in manifest.CHANNELS:
        pending = [frame for frame in (3, 4) if len(counts[channel, frame]) < 60]
        if pending:
            cells = (c for c in manifest.CODE_CELLS if manifest.GRID[c][0] == channel)
            best = max(cells, key=lambda c: sum(named[c, f] for f in pending))
            return "topup_" + best
    return None


def messages(phase):
    """Q4's fixed grid, then only the Q3 short arm while a direction needs 224s."""
    first, stop = manifest.MESSAGES[phase]
    blocks = [Block(manifest.MESSAGE, cell, first + 20 * i, 20)
              for i, cell in enumerate(manifest.GRID)]
    rows = yield from checked(blocks)
    manifest.paired(rows)
    counts, named = defaultdict(list), Counter()
    count_named(rows, counts, named)
    seed = first + len(blocks) * 20
    limit = min(seed + 1000, stop)
    while seed < limit:
        cell = next_topup(counts, named)
        if cell is None:
            break
        channel = manifest.GRID[cell.removeprefix("topup_")][0]
        # One trial can supply at most one 224 per direction. No earlier seed
        # in this batch can change the winning cell, even if every trial qualifies.
        needs = [60 - len(counts[channel, f]) for f in (3, 4)]
        n = min(limit - seed, min(need for need in needs if need > 0))
        rows = yield from checked([Block(manifest.MESSAGE, cell, seed, n)])
        count_named(rows, counts, named)
        seed += n
    return counts


def qualifying_burst(row):
    return (manifest.arm(row) == manifest.SHORT and row.burst1_named and row.short_done
            and not row.fallback)


def transfers(phase):
    """Q5 round robin. Stop before the next seed's cell depends on an outstanding result."""
    seed, stop = manifest.TRANSFERS[phase]
    counts = Counter()
    cells = manifest.CODE_CELLS
    cursor = 0
    while seed < stop and any(counts[ch] < 100 for ch in manifest.CHANNELS):
        blocks = []
        pending = Counter()
        while seed < stop:
            cell = cells[cursor]
            channel = manifest.GRID[cell][0]
            if counts[channel] < 100:
                if counts[channel] + pending[channel] == 100:
                    break
                blocks.append(Block(manifest.TRANSFER, cell, seed, 1))
                pending[channel] += 1
                seed += 1
            cursor = (cursor + 1) % len(cells)
        rows = yield from checked(blocks)
        manifest.paired(rows)
        for row in rows:
            if qualifying_burst(row):
                counts[row.channel] += 1
