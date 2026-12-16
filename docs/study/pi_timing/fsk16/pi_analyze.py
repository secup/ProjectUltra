"""Pi timing for #240: per point, push mean / p99 / max (ms) for each build, cold (one process) and
loaded (worst of four: each statistic's largest over the four), and the timers build's extra passes
(count, mean, p99, max ms). Usage: pi_analyze.py RUNS_DIR"""
import glob
import math
import os
import sys

RUNS = sys.argv[1]


def quantile(values, fraction):
    values = sorted(values)
    rank = max(1, math.ceil(fraction * len(values)))
    return values[rank - 1]


def parse(path):
    """Rows: (rung, channel, snr) -> dict, with the PASS lines that came before each row."""
    rows, passes = {}, []
    for line in open(path):
        if line.startswith('PASS '):
            passes.append(float(line.split()[1]))
            continue
        cells = [c.strip() for c in line.strip().strip('|').split('|')]
        if len(cells) < 17 or not cells[0][:1].isdigit():
            continue
        key = (cells[0], cells[1], cells[2])
        rows[key] = {'decoded': cells[3], 'wrong': cells[6], 'rx': float(cells[13]),
                     'push': float(cells[14]), 'p99': float(cells[15]), 'max': float(cells[16]),
                     'passes': passes}
        passes = []
    return rows


def main():
    results = {}
    for path in sorted(glob.glob(os.path.join(RUNS, '*.p[1-4].md'))):
        tag = os.path.basename(path).split('.')[0]
        mode, build, _ = tag.split('_', 2)
        for key, row in parse(path).items():
            results.setdefault((mode, build, key), []).append(row)
    keys = sorted({k for (_, _, k) in results}, key=lambda k: (k[0], k[1], float(k[2])))
    print('| point | build | cold mean / p99 / max | loaded (worst of 4) mean / p99 / max | decoded | wrong |')
    print('| --- | --- | --- | --- | --- | --- |')
    for key in keys:
        for build in ('onepass', 'shipped', 'timers'):
            cells = []
            for mode in ('cold', 'loaded'):
                runs = results.get((mode, build, key), [])
                if not runs:
                    cells.append('-')
                    continue
                cells.append('%.1f / %.1f / %.1f (n=%d)' % (max(r['push'] for r in runs),
                             max(r['p99'] for r in runs), max(r['max'] for r in runs), len(runs)))
            runs = results.get(('cold', build, key), [])
            decoded = runs[0]['decoded'] if runs else '-'
            wrong = ','.join(sorted({r['wrong'] for m in ('cold', 'loaded')
                                     for r in results.get((m, build, key), [])}))
            print('| %s %s %s | %s | %s | %s | %s | %s |' % (key[0], key[1], key[2], build,
                                                       cells[0], cells[1], decoded, wrong))
    print()
    print('| point | mode | passes (per process) | pass mean / p99 / max ms |')
    print('| --- | --- | --- | --- |')
    for key in keys:
        for mode in ('cold', 'loaded'):
            runs = results.get((mode, 'timers', key), [])
            allp = [p for r in runs for p in r['passes']]
            if not allp:
                continue
            print('| %s %s %s | %s | %s | %.2f / %.2f / %.2f |' % (key[0], key[1], key[2], mode,
                  ','.join(str(len(r['passes'])) for r in runs), sum(allp) / len(allp),
                  quantile(allp, 0.99), max(allp)))


main()
