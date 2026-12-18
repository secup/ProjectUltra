"""Merge the Pi render timing's render_bound outputs (registered on #276).

Per case, T is the largest maximum (integer ns) over the outputs and the Pi's
R = ceil(T x 48 / 10^6 x 1.6) + 759: 1.6 the throttle allowance, 759 the Pi pass jitter.
Usage: python3 -I merge.py --registered 75601-75650,75651-75700,75701-75750,75751-75800
                            --cases cases_c2314649.txt OUT...

No verdict is given unless every output is complete (Codex on #351): each registered seed
interval exactly once, one row per case, every output holding exactly the measurement tree's
registered cases (its cases file: a run's own outputs cannot show a case none of them printed),
and every output ending with its zero-mismatch footer. A run with any worker failed or cut short
is refused, never read.
"""

import re
import sys

ALLOWED = 27488  # samples the slowest station's answer envelope leaves the render
FOOTER = "cold/hot pairs that played differently: 0"
HEADER = re.compile(r"^seeds (\d+)-(\d+),")


class Refused(Exception):
    """An output that cannot carry a verdict."""


def interval(text):
    first, _, last = text.partition("-")
    if not (first.isdigit() and last.isdigit()) or int(first) > int(last):
        raise Refused(f"not a seed interval: {text!r}")
    return int(first), int(last)


def read(path):
    """An output's seed interval and its cases: (geometry, rung, members, keying, order, cache)
    to (mean ms, max ns)."""
    lines = open(path, encoding="utf-8").read().splitlines()
    match = HEADER.match(lines[0]) if lines else None
    if not match:
        raise Refused(f"{path}: no seed interval on its first line")
    rows = {}
    for line in lines:
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) == 11 and cells[1].isdigit():
            key = tuple(cells[:6])
            if key in rows:
                raise Refused(f"{path}: case {' '.join(key)} twice")
            rows[key] = (float(cells[6]), int(cells[8]))
    if not rows:
        raise Refused(f"{path}: no cases")
    footer = [line for line in lines if line.startswith("cold/hot pairs that played differently:")]
    if footer != [FOOTER] or lines[-1] != FOOTER:
        raise Refused(f"{path}: does not end with {FOOTER!r}")
    return (int(match.group(1)), int(match.group(2))), rows


def cases(path):
    """A measurement tree's registered cases: one a line, the six key cells, # comments."""
    keys = set()
    for line in open(path, encoding="utf-8").read().splitlines():
        if line and not line.startswith("#"):
            key = tuple(cell.strip() for cell in line.split("|"))
            if len(key) != 6 or key in keys:
                raise Refused(f"{path}: not one six-cell case a line: {line!r}")
            keys.add(key)
    if not keys:
        raise Refused(f"{path}: no cases")
    return keys


def gather(registered, expected, paths):
    """Every output read and checked against the registration; refuses on any gap."""
    outputs = [(path, read(path)) for path in paths]
    seen = sorted(seeds for _, (seeds, _) in outputs)
    if seen != sorted(registered):
        raise Refused(f"seed intervals {seen} are not the registered {sorted(registered)}")
    for path, (_, rows) in outputs:
        missing, extra = expected - set(rows), set(rows) - expected
        if missing or extra:
            raise Refused(f"{path}: {len(missing)} registered cases missing "
                          f"{sorted(missing)[:3]}, {len(extra)} unregistered {sorted(extra)[:3]}")
    return [rows for _, (_, rows) in outputs]


def allowance(t_ns):
    return -(-t_ns * 768 // 10**7) + 759  # ceil(T x 48 x 1.6 / 10^6) + 759


def report(runs):
    keys = list(runs[0])
    print("| geometry | rung | members | keying | order | cache | worst mean ms | T ns | R |")
    print("| --- | ---: | ---: | --- | --- | --- | ---: | ---: | ---: |")
    worst, frame = {}, {}
    for k in keys:
        t = max(r[k][1] for r in runs)
        print(f"| {' | '.join(k)} | {max(r[k][0] for r in runs):.2f} | {t} | {allowance(t)} |")
        for arm in (("hot", "cold") if k[5] == "direct" else (k[5],)):
            worst[arm] = max(worst.get(arm, (0, k)), (t, k))
        per = t // int(k[2])
        frame[(k[0], k[5])] = max(frame.get((k[0], k[5]), (0, k)), (per, k))
    print()
    for arm in ("hot", "cold"):
        t, k = worst[arm]
        print(f"- T_{arm} = {t} ns ({' '.join(k)}): R = {allowance(t)}, against {ALLOWED}.")
    fits = sum(allowance(max(r[k][1] for r in runs)) <= ALLOWED for k in keys)
    print(f"- Cases within {ALLOWED}: {fits} of {len(keys)}.")
    for (geometry, cache), (per, k) in sorted(frame.items()):
        print(f"- Per frame, {geometry} {cache}: T / members up to {per / 1e6:.1f} ms ({' '.join(k)}).")


def main(argv):
    if len(argv) < 5 or argv[0] != "--registered" or argv[2] != "--cases":
        sys.exit("usage: merge.py --registered A-B[,A-B...] --cases FILE OUT...")
    try:
        registered = [interval(part) for part in argv[1].split(",")]
        report(gather(registered, cases(argv[3]), argv[4:]))
    except Refused as refusal:
        sys.exit(f"refused: {refusal}")


if __name__ == "__main__":
    main(sys.argv[1:])
