"""Merge the Pi render timing's four render_bound outputs (registered on #276).

Per case, T is the largest maximum (integer ns) over the instances and the Pi's
R = ceil(T x 48 / 10^6 x 1.6) + 759: 1.6 the throttle allowance, 759 the Pi pass jitter.
Usage: python3 -I merge.py out_75601.md out_75651.md out_75701.md out_75751.md
"""

import sys

ALLOWED = 27488  # samples the slowest station's answer envelope leaves the render


def cases(path):
    rows = {}
    for line in open(path, encoding="utf-8"):
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        if len(cells) == 11 and cells[1].isdigit():
            rows[tuple(cells[:6])] = (float(cells[6]), int(cells[8]))
    return rows


def allowance(t_ns):
    return -(-t_ns * 768 // 10**7) + 759  # ceil(T x 48 x 1.6 / 10^6) + 759


def main(paths):
    runs = [cases(p) for p in paths]
    keys = list(runs[0])
    if not keys or any(set(r) != set(keys) for r in runs):
        sys.exit("the outputs do not hold the same cases")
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


if __name__ == "__main__":
    main(sys.argv[1:])
