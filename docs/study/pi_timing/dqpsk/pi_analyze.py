"""Pi timing of DQPSK as rung 3 itself (the dbpsk runs ignored): per point and build, the push (the receiver's
longest push a frame, ms) cold (one process) and loaded (worst of four processes at once), the
timers build's extra passes; then the worst read (onepass loaded max), the worst pass (timers),
the worst frame (shipped loaded max, and the bound read + 7 passes), each x1.6 in samples at
48 kHz against the slowest station's read bound. Usage: pi_analyze2.py RUNS_DIR"""
import glob
import math
import os
import sys

HOT = 1.6           # the Pi's throttled clock (1.5 GHz against 2.4)
RATE_KHZ = 48.0
BOUND = 18144       # kSlowestStationDecodeCosts' read, samples
EXTRA_PASSES = 7    # kDemapPasses - 1


def quantile(values, fraction):
    values = sorted(values)
    return values[max(1, math.ceil(fraction * len(values))) - 1]


def parse(path):
    rows, passes = {}, []
    for line in open(path):
        if line.startswith('PASS '):
            passes.append(float(line.split()[1]))
            continue
        c = [x.strip() for x in line.strip().strip('|').split('|')]
        if len(c) < 17 or not c[0][:1].isdigit():
            continue
        frames = int(c[3].split('/')[1])
        rows[(c[1], c[11], c[2])] = {'decoded': c[3], 'wrong': c[6], 'rx': float(c[13]),
                                     'push': float(c[14]), 'p99': float(c[15]),
                                     'max': float(c[16]), 'passes': passes, 'frames': frames}
        passes = []
    return rows


def samples(ms):
    return ms * HOT * RATE_KHZ


def main():
    runs = sys.argv[1]
    res = {}
    for path in sorted(glob.glob(os.path.join(runs, '*_dqpsk_*.p[1-4].md'))):
        mode, build, _ = os.path.basename(path).split('.')[0].split('_', 2)
        for key, row in parse(path).items():
            res.setdefault((mode, build, key), []).append(row)
    keys = sorted({k for (_, _, k) in res}, key=lambda k: (k[0], float(k[1]), float(k[2])))
    print('| point (channel, ppm, dB) | build | cold rx / push mean / p99 / max ms '
          '| loaded (worst of 4) rx / push mean / p99 / max ms | decoded (cold) |')
    print('| --- | --- | --- | --- | --- |')
    for key in keys:
        for build in ('onepass', 'shipped', 'timers'):
            cells = []
            for mode in ('cold', 'loaded'):
                rs = res.get((mode, build, key), [])
                cells.append('-' if not rs else '%.0f / %.1f / %.1f / %.1f (n=%d)' % (
                    max(r['rx'] for r in rs), max(r['push'] for r in rs),
                    max(r['p99'] for r in rs), max(r['max'] for r in rs), len(rs)))
            rs = res.get(('cold', build, key), [])
            print('| %s %s %s | %s | %s | %s | %s |' % (key + (build,) + tuple(cells) +
                                                       (rs[0]['decoded'] if rs else '-',)))
    print()
    print('| point | mode | extra passes a frame | pass mean / p99 / max ms |')
    print('| --- | --- | --- | --- |')
    for key in keys:
        for mode in ('cold', 'loaded'):
            rs = res.get((mode, 'timers', key), [])
            allp = [p for r in rs for p in r['passes']]
            if allp:
                per = sum(len(r['passes']) for r in rs) / sum(r['frames'] for r in rs)
                print('| %s %s %s | %s | %.1f | %.2f / %.2f / %.2f |' % (key + (mode, per,
                      sum(allp) / len(allp), quantile(allp, 0.99), max(allp))))
    print()
    for mode in ('cold', 'loaded'):
        if not any(m == mode for (m, _, _) in res):
            continue
        read = max(r['max'] for (m, b, _), rs in res.items() if m == mode and b == 'onepass'
                   for r in rs)
        frame = max(r['max'] for (m, b, _), rs in res.items() if m == mode and b == 'shipped'
                    for r in rs)
        allp = [p for (m, b, _), rs in res.items() if m == mode and b == 'timers'
                for r in rs for p in r['passes']]
        worst_pass, p99 = max(allp), quantile(allp, 0.99)
        bound = read + EXTRA_PASSES * worst_pass
        print('%s: worst read %.1f ms -> %.0f samples; worst pass %.2f ms -> %.0f (p99 %.2f -> %.0f);'
              ' worst frame measured %.1f ms -> %.0f; bound read + 7 worst passes %.1f ms -> %.0f;'
              ' against %d' % (mode, read, samples(read), worst_pass, samples(worst_pass), p99,
                               samples(p99), frame, samples(frame), bound, samples(bound), BOUND))


main()
