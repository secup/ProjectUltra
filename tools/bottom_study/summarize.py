# SNR at FER 10 % and 1 % (log-linear interpolation between the bracketing 200-frame points),
# from the bottom_study result files. '<' / '>' mark a crossing outside the measured range.
import sys, glob, os, math
def load(p):
    pts = []; head = ""
    for line in open(p):
        if line.startswith("# snr"): continue
        if line.startswith("#"): head = line[2:].strip(); continue
        f = line.split()
        if len(f) < 7: continue
        try: float(f[0])
        except ValueError: continue
        pts.append(dict(snr=float(f[0]), n=int(f[1]), fails=int(f[2]), fer=float(f[3]), miss=int(f[6]), trms=float(f[7]), crms=float(f[8]), rx=float(f[11]) if len(f) > 11 else 0, papr=float(f[12]) if len(f) > 12 else 0))
    pts.sort(key=lambda d: d["snr"])
    return head, pts
def cross(pts, p):
    # A point exactly at p is the crossing itself (e.g. 2/200 at the grid's last SNR for 1 %), not
    # a bound: equality closes the bracket at either end.
    if not pts: return "n/a"
    if pts[0]["fer"] < p: return "<%.1f" % pts[0]["snr"]
    for a, b in zip(pts, pts[1:]):
        if a["fer"] >= p >= b["fer"]:
            if a["fer"] == p: return "%.2f" % a["snr"]
            fa = math.log(a["fer"]); fb = math.log(max(b["fer"], 0.5 / b["n"]))
            return "%.2f" % (a["snr"] + (math.log(p) - fa) * (b["snr"] - a["snr"]) / (fb - fa))
    if pts[-1]["fer"] == p: return "%.2f" % pts[-1]["snr"]
    return ">%.1f" % pts[-1]["snr"]
for d in sys.argv[1:]:
    for p in sorted(glob.glob(os.path.join(d, "*.txt"))):
        if os.path.basename(p) in ("head.txt", "queue.txt", "queue2.txt", "queue_main.txt"): continue
        head, pts = load(p)
        if not pts: continue
        misses = " ".join("%g:%d" % (q["snr"], q["miss"]) for q in pts if q["miss"])
        rx = sum(q["rx"] for q in pts) / len(pts)
        print("%-28s %-8s 10%% %-7s 1%% %-7s rx %6.1f ms papr %.2f  miss[%s]" % (os.path.basename(p)[:-4], "", cross(pts, 0.1), cross(pts, 0.01), rx, pts[0]["papr"], misses))
