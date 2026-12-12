#!/usr/bin/env python3
"""replay_score.py - score a build's receiver on the replay corpus (N4, docs/REPLAY_CORPUS.md "Scores").

The replay fingerprints (tools/replay_corpus.sh) prove a refactor decodes identically. A rebuilt
receiver decodes differently by design, so it is judged on a score instead: each station's recorded
RX audio is replayed through BUILD/ultra_replay and what it decoded is matched against what its PEER
transmitted, from the peer's TX ledger (phy/frame.tx and phy/tone_ack.tx in the peer bundle's
journal; ModemEngine writes one line per frame and tone ACK it renders, with the FNV-1a 64 of the
frame's bytes, include/ultra/fnv1a.hpp).

Per bundle (one station of one case):
  frames_sent    distinct frames the peer rendered (by hash; a resend of the same bytes counts once)
  frames_heard   of those, how many the replay decoded
  frames_false   frames the replay decoded that neither station rendered (a false CRC pass, or a
                 decoder that rebuilds a frame's bytes differently from the sender's)
  tones_sent     tone bursts the peer rendered (data ACK/NACKs and tone CONNECT_ACKs)
  tones_heard    of those, how many the replay's tone-ACK monitor reported (type, group, mask)
  tones_false    tone detections matching no rendered tone
  cpu_s          the replay process's user + system CPU time

  tools/replay_score.py [--build DIR] [--corpus DIR] [--out FILE] [-j N] [--case NAME]...
      Score BUILD on CORPUS; print the table and write the scores as JSON (default
      replay_score_<build commit>.json).
  tools/replay_score.py --compare A.json B.json
      Per-bundle and total deltas of B against A. Exit 1 when B is worse on any total (fewer frames
      or tones heard, more false frames or tones); CPU is reported, not judged.

A corpus recorded before the TX ledger existed has nothing to score against: re-record it
(tools/replay_corpus.sh --record) with a build that writes the ledger.
"""

import argparse
import json
import os
import subprocess
import sys
import tempfile
import zipfile
from collections import Counter
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
NON_DATA_TYPES = {"GROUP", "TONE_ACK", "TONE_NACK"}


def read_ledger(bundle):
    """The TX ledger of one station's bundle: (frame hashes, [tone tuples])."""
    frames, tones = set(), []
    with zipfile.ZipFile(bundle) as z:
        with z.open("events/session.jsonl") as f:
            for raw in f:
                try:
                    e = json.loads(raw)
                except ValueError:
                    continue
                if e.get("component") != "phy":
                    continue
                fields = e.get("fields") or {}
                if e.get("event") == "frame.tx" and "hash" in fields:
                    frames.add(fields["hash"])
                elif e.get("event") == "tone_ack.tx":
                    tones.append((fields.get("type"), int(fields.get("group", -1)),
                                  int(fields.get("mask", -1))))
    return frames, tones


def replay(build, bundle, out_json):
    """Runs ultra_replay; returns (report dict, cpu seconds)."""
    cmd = ["nice", "-n", "10", os.path.join(build, "ultra_replay"), "--bundle", bundle,
           "--json", out_json]
    p = subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    _, status, usage = os.wait4(p.pid, 0)
    p.returncode = os.waitstatus_to_exitcode(status)
    cpu = usage.ru_utime + usage.ru_stime
    if p.returncode != 0 or not os.path.exists(out_json):
        raise RuntimeError(f"ultra_replay failed ({p.returncode}) on {bundle}")
    with open(out_json) as f:
        return json.load(f), cpu


def score_bundle(build, case_dir, station, peer, tmp):
    bundle = os.path.join(case_dir, f"{station}.zip")
    peer_frames, peer_tones = read_ledger(os.path.join(case_dir, f"{peer}.zip"))
    own_frames, _ = read_ledger(bundle)
    if not peer_frames:
        raise RuntimeError(f"{case_dir}/{peer}.zip has no TX ledger (phy/frame.tx with a hash): "
                           "re-record the corpus with a build that writes it")
    report, cpu = replay(build, bundle, os.path.join(tmp, f"{os.path.basename(case_dir)}_{station}.json"))
    decoded = set()
    for fr in report.get("replay_frames", []):
        if fr.get("outcome") != "frame.rx" or fr.get("frame_type") in NON_DATA_TYPES:
            continue
        if fr.get("payload_hash"):
            decoded.add(fr["payload_hash"])
    detections = Counter((d.get("type"), int(d.get("group_seq", -1)), int(d.get("frame_mask", -1)))
                         for d in report.get("tone_ack_detections", []))
    sent_tones = Counter(peer_tones)
    tones_heard = sum(min(n, detections[k]) for k, n in sent_tones.items())
    return {
        "frames_sent": len(peer_frames),
        "frames_heard": len(peer_frames & decoded),
        "frames_false": len(decoded - peer_frames - own_frames),
        "tones_sent": sum(sent_tones.values()),
        "tones_heard": tones_heard,
        "tones_false": sum(detections.values()) - tones_heard,
        "cpu_s": round(cpu, 2),
    }


def recorded_commit(case_dir):
    """The commit a case was recorded at: the last line of its case.cmd (replay_corpus.sh --record)."""
    try:
        with open(os.path.join(case_dir, "case.cmd")) as f:
            lines = [ln.strip() for ln in f if ln.strip()]
        return lines[-1][:12] if lines else "unknown"
    except OSError:
        return "unknown"


def build_commit(build):
    try:
        out = subprocess.run([os.path.join(build, "ultra_replay"), "--version"], capture_output=True,
                             text=True, check=True).stdout
        return out.split("commit=")[1].split()[0]
    except (OSError, subprocess.CalledProcessError, IndexError):
        return "unknown"


TOTAL_KEYS = ("frames_sent", "frames_heard", "frames_false", "tones_sent", "tones_heard",
              "tones_false", "cpu_s")


def totals(scores):
    t = {k: 0 for k in TOTAL_KEYS}
    for case in scores["cases"].values():
        for s in case.values():
            for k in TOTAL_KEYS:
                t[k] += s[k]
    t["cpu_s"] = round(t["cpu_s"], 2)
    return t


def print_row(name, s):
    fy = s["frames_heard"] / s["frames_sent"] if s["frames_sent"] else 0.0
    ty = s["tones_heard"] / s["tones_sent"] if s["tones_sent"] else float("nan")
    print(f"{name:34s} {s['frames_heard']:4d}/{s['frames_sent']:<4d} {fy:6.1%} "
          f"{s['frames_false']:5d}  {s['tones_heard']:4d}/{s['tones_sent']:<4d} {ty:6.1%} "
          f"{s['tones_false']:5d} {s['cpu_s']:8.1f}")


def header():
    print(f"{'bundle':34s} {'frames':>9s} {'yield':>6s} {'false':>5s}  {'tones':>9s} {'yield':>6s} "
          f"{'false':>5s} {'cpu s':>8s}")


def cmd_score(args):
    build = os.path.abspath(args.build)
    corpus = os.path.abspath(os.path.expanduser(args.corpus))
    cases = sorted(d for d in os.listdir(corpus)
                   if os.path.isfile(os.path.join(corpus, d, "alpha.zip")) and
                   os.path.isfile(os.path.join(corpus, d, "bravo.zip")))
    if args.case:
        cases = [c for c in cases if c in args.case]
    if not cases:
        sys.exit(f"no cases with alpha.zip + bravo.zip in {corpus}")
    commit = build_commit(build)
    recorded = sorted({recorded_commit(os.path.join(corpus, c)) for c in cases})
    scores = {"build": build, "build_commit": commit, "corpus": corpus,
              "corpus_recorded_commit": ",".join(recorded), "cases": {}}
    jobs = [(c, st, peer) for c in cases for st, peer in (("alpha", "bravo"), ("bravo", "alpha"))]
    with tempfile.TemporaryDirectory() as tmp, ThreadPoolExecutor(max_workers=args.jobs) as pool:
        futures = {j: pool.submit(score_bundle, build, os.path.join(corpus, j[0]), j[1], j[2], tmp)
                   for j in jobs}
        for (case, station, _), fut in futures.items():
            scores["cases"].setdefault(case, {})[station] = fut.result()
    scores["totals"] = totals(scores)
    print(f"build {commit}, corpus recorded at {scores['corpus_recorded_commit']}")
    header()
    for case in cases:
        for station in ("alpha", "bravo"):
            print_row(f"{case}/{station}", scores["cases"][case][station])
    print_row("TOTAL", scores["totals"])
    out = args.out or f"replay_score_{commit[:12]}.json"
    with open(out, "w") as f:
        json.dump(scores, f, indent=1, sort_keys=True)
    print(f"scores -> {out}")


def cmd_compare(path_a, path_b):
    a, b = json.load(open(path_a)), json.load(open(path_b))
    print(f"A {a['build_commit']}  ->  B {b['build_commit']}")
    print(f"{'bundle':34s} {'heard A->B':>13s} {'false A->B':>11s} {'tones A->B':>12s} {'cpu A->B':>14s}")
    for case in sorted(set(a["cases"]) | set(b["cases"])):
        for station in ("alpha", "bravo"):
            sa = a["cases"].get(case, {}).get(station)
            sb = b["cases"].get(case, {}).get(station)
            if not sa or not sb:
                print(f"{case}/{station}: only in {'A' if sa else 'B'}")
                continue
            mark = "" if (sa["frames_heard"], sa["frames_false"], sa["tones_heard"]) == \
                (sb["frames_heard"], sb["frames_false"], sb["tones_heard"]) else "  *"
            print(f"{case + '/' + station:34s} {sa['frames_heard']:5d} -> {sb['frames_heard']:<5d} "
                  f"{sa['frames_false']:4d} -> {sb['frames_false']:<4d} "
                  f"{sa['tones_heard']:4d} -> {sb['tones_heard']:<4d} "
                  f"{sa['cpu_s']:6.1f} -> {sb['cpu_s']:<6.1f}{mark}")
    ta, tb = a["totals"], b["totals"]
    print(f"TOTAL frames heard {ta['frames_heard']} -> {tb['frames_heard']} (of {tb['frames_sent']}), "
          f"false {ta['frames_false']} -> {tb['frames_false']}, tones heard {ta['tones_heard']} -> "
          f"{tb['tones_heard']} (of {tb['tones_sent']}), false tones {ta['tones_false']} -> "
          f"{tb['tones_false']}, CPU {ta['cpu_s']:.1f} -> {tb['cpu_s']:.1f} s")
    if a.get("corpus_recorded_commit") != b.get("corpus_recorded_commit"):
        print("WARNING: the two scores come from different corpus recordings")
    worse = (tb["frames_heard"] < ta["frames_heard"] or tb["frames_false"] > ta["frames_false"] or
             tb["tones_heard"] < ta["tones_heard"] or tb["tones_false"] > ta["tones_false"])
    better = (tb["frames_heard"] > ta["frames_heard"] or tb["frames_false"] < ta["frames_false"] or
              tb["tones_heard"] > ta["tones_heard"] or tb["tones_false"] < ta["tones_false"])
    print("VERDICT: " + ("WORSE" if worse else "BETTER" if better else "EQUAL"))
    return 1 if worse else 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--build", default=os.path.join(ROOT, "build"))
    ap.add_argument("--corpus", default=os.environ.get("ULTRA_REPLAY_CORPUS",
                                                       "~/Projects/ultra-replay-corpus-2026-12-12"))
    ap.add_argument("--out")
    ap.add_argument("-j", "--jobs", type=int, default=2)
    ap.add_argument("--case", action="append")
    ap.add_argument("--compare", nargs=2, metavar=("A", "B"))
    args = ap.parse_args()
    if args.compare:
        sys.exit(cmd_compare(*args.compare))
    cmd_score(args)


if __name__ == "__main__":
    main()
