#!/usr/bin/env python3
"""Summarize ack_study outputs: the SNR at which each miss curve crosses a loss target.

python3 -I tools/ack_study/summarize.py DIR [TARGET ...]   (targets default 0.2 0.1 0.05)

Reads every DIR/*.txt. A miss run's crossing is log-loss interpolated between the two grid points
that bracket the target (a point exactly at the target is the crossing); a curve that never
reaches the target is a bound ("> last SNR") and one already below it at its first point a bound
the other way ("< first SNR"). Noise and mismatch runs print their false acceptance per turn.
"""

import math
import os
import sys


def rows(path):
    head, out = "", []
    with open(path) as f:
        for line in f:
            if line.startswith("# ") and not line.startswith("# snr"):
                head = head or line[2:].strip()
                continue
            if line.startswith("#") or not line.strip():
                continue
            v = line.split()
            try:
                out.append([float(x) for x in v[:8]] + v[8:])
            except ValueError:
                continue
    return head, out


def cross(pts, p):
    """pts: [(snr, loss)] ascending SNR, loss falling. The SNR where loss = p."""
    if not pts:
        return "-"
    if pts[0][1] <= p:
        return f"<= {pts[0][0]:g}" if pts[0][1] < p else f"{pts[0][0]:.2f}"
    for (s0, l0), (s1, l1) in zip(pts, pts[1:]):
        if l0 >= p >= l1:
            if l1 == p:
                return f"{s1:.2f}"
            if l1 == 0.0:  # log interpolation needs a floor: half a trial
                l1 = 0.5 / 200
            t = (math.log(l0) - math.log(p)) / (math.log(l0) - math.log(l1))
            return f"{s0 + t * (s1 - s0):.2f}"
    return f"> {pts[-1][0]:g}"


def main():
    d = sys.argv[1]
    targets = [float(x) for x in sys.argv[2:]] or [0.2, 0.1, 0.05]
    for name in sorted(os.listdir(d)):
        if not name.endswith(".txt"):
            continue
        head, rs = rows(os.path.join(d, name))
        tag = name[:-4]
        if " noise," in head or " mismatch," in head:
            for r in rs:
                print(f"{tag:22s} snr {r[0]:6.2f} windows {int(r[1])} offered {r[3]:.1f} distinct {r[4]:.2f} "
                      f"false accept/turn {r[5]:.2e}")
            continue
        pts = sorted((r[0], r[5]) for r in rs)
        cells = "  ".join(f"{s:g}:{int(r[3])}/{int(r[1])}" for s, r in sorted((r[0], r) for r in rs))
        wrong = sum(int(r[4]) for r in rs)
        xs = "  ".join(f"{int(p * 100)}%: {cross(pts, p)}" for p in targets)
        print(f"{tag:22s} {xs}  | {cells}" + (f"  WRONG {wrong}" if wrong else ""))


if __name__ == "__main__":
    main()
