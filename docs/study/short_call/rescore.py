"""Rescore the noise-reference screen's journals at other glrt levels (descriptive only).

The journals keep each trial's presence score Z(w0), its class and its near and far margins D, so
glrt's decision at any (Z, delta_near, delta_far) is recomputed exactly. Every row is first replayed
at the run's own levels and must reproduce the journal's own glrt decision, or the script stops.
Usage: python -I rescore.py <run dir> <reference> <Z> <delta_near> <delta_far> [chain ...]
(e.g. local 73.664520 31.691005 44.362398: Codex's certified local law, 125450)."""
import os
import sys

TRIALS = 400
F_OWN, F_CLASS, F_SENT_DEAF, F_NEAR_D, F_FAR_D, F_ACC = 9, 10, 8, 36, 41, 43
RUN_LEVELS = {"local87": (None, 30.5, 42.1), "local": (None, 28.086488, 36.108331), "fitted": (None, 21.565239, 27.253776),
              "flat": (None, 21.565239, 27.253776)}


class Malformed(Exception):
    pass


def require(c, what):
    if not c:
        raise Malformed(what)


def rows(path):
    z = None
    out = []
    with open(path) as f:
        for line in f:
            if line.startswith("# Z "):
                z = float(line.split()[2])
            if line.startswith("#") or not line.strip():
                continue
            v = line.split()
            # A missed chirp is judged nowhere: its row stops at the chirp field's 0.
            require(len(v) == 57 or (len(v) >= 5 and v[4] == "0"), "%s: row of %d fields" % (path, len(v)))
            out.append(v)
    require(z is not None, "%s: no Z line" % path)
    return z, out


def accept(v, z, dn, df):
    if v[4] == "0":
        return False
    return float(v[F_OWN]) >= z and float(v[F_NEAR_D]) > dn and float(v[F_FAR_D]) > df


O, REF = sys.argv[1], sys.argv[2]
Z_NEW, DN, DF = map(float, sys.argv[3:6])
CHAINS = sys.argv[6:] or ["none", "300_2700_150", "300_2700_300"]
for chain in CHAINS:
    tag = "%s-%s_" % (REF, chain)
    names = sorted(n[len(tag):-len(".journal")] for n in os.listdir(O)  # finished runs only
                   if n.startswith(tag) and n.endswith(".journal") and os.path.exists(
                       os.path.join(O, n[:-len(".journal")] + ".txt")))
    print("==== %s %s: %d journals ====" % (REF, chain, len(names)))
    for name in names:
        z_run, rs = rows(os.path.join(O, tag + name + ".journal"))
        _, dn_run, df_run = RUN_LEVELS[REF]
        for v in rs:  # the replay at the run's own levels must reproduce its decision
            require(accept(v, z_run, dn_run, df_run) == (v[4] == "1" and v[F_ACC] == "1"),
                    "%s%s: seed %s snr %s replay differs" % (tag, name, v[2], v[1]))
        if name == "null":
            print("  null: windows %d, glrt accepted %d at the run's levels, %d at the new" %
                  (len(rs), sum(v[F_ACC] == "1" for v in rs), sum(accept(v, Z_NEW, DN, DF) for v in rs)))
            continue
        cells = {}
        for v in rs:
            c = cells.setdefault(float(v[1]), [0, 0, 0, 0, 0])
            c[0] += 1
            old, new = v[4] == "1" and v[F_ACC] == "1", accept(v, Z_NEW, DN, DF)
            right = v[4] == "1" and v[F_CLASS] == v[F_SENT_DEAF]
            c[1] += old and right
            c[2] += new and right
            c[3] += new and not right and v[4] == "1" and int(v[F_CLASS]) < int(v[F_SENT_DEAF])  # unsafe: too low
            c[4] += new
        for snr, c in cells.items():
            require(c[0] == TRIALS or name.startswith("null"), "%s%s: %g has %d rows" % (tag, name, snr, c[0]))
        if name.startswith("near"):
            print("  %-26s accepted at new levels %d (all false)" % (name, sum(c[4] for c in cells.values())))
        else:
            print("  %-22s success run->new: %s; unsafe %d" % (
                name, " ".join("%g:%d->%d" % (s, c[1], c[2]) for s, c in sorted(cells.items())
                               if s < 10), sum(c[3] for c in cells.values())))
