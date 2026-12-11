#!/usr/bin/env python3
"""The tone-ACK response tail of GUI gate runs: how long after a DATA burst ends its ACK starts.

The measurement round_timing's guard is priced on (L6 T2b). Point it at one or more gate output
directories (tools/gui_qso_scenario.sh --out DIR); it finds every alpha.log / bravo.log below them.

Per DATA round, on the sender's ACK-monitor stream (48 kHz samples):
  key-up     the monitor's arm position (fed=), logged right after the burst is queued
  burst end  key-up + the burst's waveform samples ('TX Burst: N frames -> S samples') + keying;
             on OFDM exactly the warm-sync seed's delay minus ModemEngine's 200 ms turnaround
  ACK start  the detected ACK's first Costas symbol; ACK end = start + 34 x symbol_ms
  response   ACK start - burst end: the receiver's decode, its hold, its keying lead, a VOX hang
  margin     the monitor window's deadline - ACK end: what the sender's RTO left

Cross-check. Every round's response is computed a second time from wall-clock log times (burst line
+ its airtime; the detection's log time - its fixed detection latency - the ACK's airtime). A round
whose two readings disagree by more than 0.5 s had a stream counter out of step with real time - a
CPU-starved station, a monitor restart - and is dropped and listed: a starved station reads the
response LOW, the dangerous direction for a guard. The spread of the two readings about their
median is the scheduling jitter.

Held out of the tail:
  - rounds where the peer keyed its station ID ahead of the ACK (INV-STATION-ID-001: a scheduled
    ~5 s IDENT, priced as its own term, once early from a responder named by no frame, then every
    8 min per station);
  - expired windows (no ACK decoded: a lost ACK, not a response time).
Split: 'clean' rounds (a NEW group acknowledged with no holes, mask 0) vs 'holes' (the receiver lost
frames, or lost the whole group and repeated its previous ACK, same group_seq, mask 0; a
lost tail is answered by its group timeout, round_timing's rx_response term, not by the guard).
The split holds for OFDM only: an MC-DPSK ACK reads mask 0 whether or not a compact frame was lost
(the loss shows as a base that did not advance), so every MC-DPSK round lands in 'clean'.

Usage: tools/ack_response_tail.py DIR [DIR ...] [--tail N]
"""
import glob
import os
import re
import sys

TS = re.compile(r'^\[\s*([\d.]+)\]')
TXB = re.compile(r'\] TX Burst: (\d+) frames -> (\d+) samples \(([^,)]+)')
SEED = re.compile(r'warm-sync arrival seeded from local TX: now=(\d+) delay=(\d+)')
ARM = re.compile(r'ToneBurstAckMonitor armed: window_samples=(\d+) fed=(\d+) deadline=(\d+)')
DET = re.compile(r'ToneBurstAck monitor: detected group_seq=(\d+) .*mask=0x([0-9A-Fa-f]+) .*symbol_ms=(\d+) stream_offset=(\d+)')
EXP = re.compile(r'ToneBurstAckMonitor: armed window EXPIRED')
ID_AHEAD = 'ahead of the tone ACK'

FS = 48000
TURNAROUND = 9600         # ModemEngine::turnaround_delay_ms_ (200 ms), inside the warm-sync seed
KEYING = 7200 + 2400      # connection_policy::kDefaultTxLeadInMs 150 + kDefaultTxTailMs 50
ACK_SYMBOLS = 34          # tone_burst_ack::kTotalSymbols
DETECT_LATENCY_S = 0.35   # log time of a detection after the ACK's end (measured, stable per run)
DISAGREE_MS = 500.0
VOX_TAGS = ('50_500', 'vox')


def q(v, p):
    return v[min(len(v) - 1, int(p * (len(v) - 1) + 0.5))]


def scan(log, out):
    run = os.path.basename(os.path.dirname(log))
    peer = os.path.join(os.path.dirname(log),
                        'bravo.log' if os.path.basename(log) == 'alpha.log' else 'alpha.log')
    peer_ids = []
    if os.path.exists(peer):
        with open(peer, encoding='utf-8', errors='replace') as f:
            for line in f:
                if ID_AHEAD in line:
                    m = TS.search(line)
                    if m:
                        peer_ids.append(float(m.group(1)))
    burst = seed = arm = orphan = None
    last_seq = None  # the group_seq of the previous ACK this log decoded
    with open(log, encoding='utf-8', errors='replace') as f:
        for line in f:
            tm = TS.search(line)
            t = float(tm.group(1)) if tm else None
            m = TXB.search(line)
            if m:
                samples, mode = int(m.group(2)), m.group(3)
                if orphan and t is not None and t - orphan[0] <= 0.1:
                    # Older builds log the arm just before the burst line: pair them.
                    arm = (orphan[1] + samples + KEYING, orphan[2], mode, t + (samples + KEYING) / FS)
                    orphan = burst = seed = None
                    continue
                burst = (samples, mode, t)
                seed = arm = None
                continue
            m = SEED.search(line)
            if m and burst:
                seed = (int(m.group(1)), int(m.group(2)))
                continue
            m = ARM.search(line)
            if m:
                fed, deadline = int(m.group(2)), int(m.group(3))
                if burst:
                    if seed and abs(seed[0] - fed) <= 2400:
                        end = seed[0] + seed[1] - TURNAROUND
                    else:
                        end = fed + burst[0] + KEYING
                    wall_end = burst[2] + (burst[0] + KEYING) / FS if burst[2] is not None else None
                    arm = (end, deadline, burst[1], wall_end)
                else:
                    arm = None
                    orphan = (t, fed, deadline) if t is not None else None
                burst = None
                continue
            if EXP.search(line):
                if arm:
                    out['expired'].append((run, arm[2]))
                arm = None
                continue
            m = DET.search(line)
            if not m:
                continue
            seq, mask, sym, start = int(m.group(1)), int(m.group(2), 16), int(m.group(3)), int(m.group(4))
            # An ACK naming the group the previous ACK named is a repeat: the receiver decoded
            # nothing new (a whole group lost), whatever its mask says.
            repeat = seq == last_seq
            last_seq = seq
            if not arm:
                continue
            end, deadline, mode, wall_end = arm
            arm = None
            ack_end = start + ACK_SYMBOLS * sym * FS // 1000
            resp = (start - end) * 1000.0 / FS
            if wall_end is not None and t is not None:
                wall_resp = (t - DETECT_LATENCY_S - ACK_SYMBOLS * sym / 1000.0 - wall_end) * 1000.0
                out['jitter'].append(wall_resp - resp)
                if abs(wall_resp - resp) > DISAGREE_MS:
                    out['disagree'].append((run, mode, sym, round(resp), round(wall_resp)))
                    continue
            if wall_end is not None and t is not None and any(wall_end - 1.0 <= x <= t for x in peer_ids):
                out['ident'].append((run, mode, sym, round(resp)))
                continue
            out['rounds'].append({'run': run, 'mode': mode, 'resp': resp, 'margin': (deadline - ack_end) * 1000.0 / FS,
                                  'sym': sym, 'clean': mask == 0 and not repeat,
                                  'vox': any(tag in run for tag in VOX_TAGS)})


def report(name, g):
    if not g:
        return
    r = sorted(x['resp'] for x in g)
    mg = sorted(x['margin'] for x in g)
    print(f'{name:22s} n={len(g):5d}  response p50 {q(r, .5):6.0f} p99 {q(r, .99):6.0f} p99.9 {q(r, .999):6.0f} '
          f'max {r[-1]:6.0f}  | margin min {mg[0]:6.0f}  (n < 1000: p99.9 is not estimable; quote max + n)'
          if len(g) < 1000 else
          f'{name:22s} n={len(g):5d}  response p50 {q(r, .5):6.0f} p99 {q(r, .99):6.0f} p99.9 {q(r, .999):6.0f} '
          f'max {r[-1]:6.0f}  | margin min {mg[0]:6.0f}')


def main(argv):
    tail = 0
    if '--tail' in argv:
        i = argv.index('--tail')
        tail = int(argv[i + 1])
        del argv[i:i + 2]
    if not argv:
        print(__doc__)
        return 2
    out = {'rounds': [], 'expired': [], 'disagree': [], 'ident': [], 'jitter': []}
    for root in argv:
        for log in sorted(glob.glob(os.path.join(root, '**', '*.log'), recursive=True)):
            if os.path.basename(log) in ('alpha.log', 'bravo.log'):
                scan(log, out)
    rows = out['rounds']
    print(f"rounds with an ACK: {len(rows)}  expired windows: {len(out['expired'])}  "
          f"runs: {len({x['run'] for x in rows})}  (ms throughout)")
    report('ALL', rows)
    for mode in sorted({x['mode'] for x in rows}):
        g = [x for x in rows if x['mode'] == mode]
        report(mode, g)
        report(f'  {mode} clean', [x for x in g if x['clean']])
        report(f'  {mode} holes', [x for x in g if not x['clean']])
        report(f'  {mode} vox', [x for x in g if x['vox']])
    near = [x for x in rows if x['margin'] < 1200]
    print(f'ACKs ending within 1.2 s of the RTO deadline: {len(near)}')
    for x in near:
        print(f"   {x['run']:26s} {x['mode']:11s} sym {x['sym']:3d}  margin {x['margin']:5.0f}")
    print(f"rounds with the peer's station ID ahead of the ACK (held out): {len(out['ident'])}")
    print(f"rounds dropped, stream and wall-clock disagree by > {DISAGREE_MS:.0f} ms: {len(out['disagree'])}")
    for d in out['disagree'][:12]:
        print('  ', d)
    if out['jitter']:
        j = sorted(out['jitter'])
        med = j[len(j) // 2]
        d = sorted(abs(x - med) for x in j)
        print(f'scheduling jitter about its median ({med:.0f}): n={len(d)} p99 {q(d, .99):.0f} '
              f'p99.9 {q(d, .999):.0f} max {d[-1]:.0f}')
    if tail:
        print('longest responses:')
        for x in sorted(rows, key=lambda x: -x['resp'])[:tail]:
            print(f"   {x['run']:26s} {x['mode']:11s} sym {x['sym']:3d} clean={int(x['clean'])} {x['resp']:6.0f}")
    return 0


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
