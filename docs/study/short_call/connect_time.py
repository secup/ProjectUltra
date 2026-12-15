"""Expected connect time: (ii) short call + glrt + fallback against (i) the full CONNECT.
Delta = p (T_short - T_full) + (1 - p) W. Frames 3 and 4 at 16-FSK short control below the DBPSK
floor (AWGN -6, fading 0 dB), DBPSK above; answer, frames 3/4 and the full CONNECT assumed to
succeed (they cost both arms alike below their floors; the short path's own losses are unmeasured)."""
import sys
CALL, ANSWER = 2.053, 2.117
FRAME = {"16fsk": 4.677, "dbpsk": 2.971, "dqpsk": 2.117}
STATION = {  # measured full exchange (session.md), per-gap time, deaf-after class
    "PTT": dict(full=16.74, gap=0.47, deaf=0.17),
    "VOX": dict(full=17.04, gap=0.77, deaf=0.68),
}
G2, ENVELOPE, CHIRP = 0.02, 1.5, 1.25
def short_time(rung, st): return CALL + ANSWER + 2 * FRAME[rung] + 3 * st["gap"]
def waste(st): return CALL + st["deaf"] + G2 + ENVELOPE + CHIRP
def curve(path):
    out = []
    for line in open(path):
        if line.startswith("#"): continue
        v = line.split()
        if v[1] == "glrt": out.append((float(v[0]), int(v[6]) / 400.0))
    return [(s, p) for s, p in out if s < 5]
O = sys.argv[1]
for st_name, st in STATION.items():
    W = waste(st)
    print("%s: W %.2f s; saving per decided call: 16-FSK %.2f, DBPSK %.2f, DQPSK %.2f s; break-even p: %.2f / %.2f / %.2f" % (
        st_name, W, *(st["full"] - short_time(r, st) for r in ("16fsk", "dbpsk", "dqpsk")),
        *(W / (W + st["full"] - short_time(r, st)) for r in ("16fsk", "dbpsk", "dqpsk"))))
    for ch, floor in (("awgn", -6.0), ("good", 0.0), ("moderate", 0.0), ("poor", 0.0)):
        row = []
        for snr, p in curve("%s/pd_%s_genie_lead.txt" % (O, ch)):
            rung = "16fsk" if snr < floor else "dbpsk"
            delta = p * (short_time(rung, st) - st["full"]) + (1 - p) * W
            row.append("%g:%+.1f" % (snr, delta))
        print("  %-8s %s" % (ch, " ".join(row)))
