"""Pool same-turn OFDM calibration by profile, with whole seeds as independent units."""

import argparse
from array import array
from collections import defaultdict
import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parent))
from score_replay import (ACQUISITION, CALIBRATION, KEY, RELIABILITY, RUNGS, TAILS,
                          Scores, acquisition, bin_row, load, pairs, require, split, summary_row)


def files(plan):
    by_run = defaultdict(list)
    with plan.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        require(next(reader, None) == ["trajectory", "file"], "invalid plan header")
        for name, path in reader:
            require(name and path, "empty trajectory or file")
            by_run[name].append(plan.parent / path)
    require(by_run, "empty replay plan")
    return by_run


def trajectories(plan, partition):
    require(partition in ("training", "selection", "confirmation"), "invalid seed split")
    profiles = defaultdict(set)
    dimensions = None
    for name, paths in files(plan).items():
        key, arms, payload = load(paths)
        seed, channel, snr, dial, bursts, turn = key
        seed = int(seed)
        require(split(seed) == partition, f"{name} outside {partition}")
        profile = channel, float(snr), float(dial)
        require(profile not in profiles[seed], f"{name} repeated seed/profile")
        profiles[seed].add(profile)
        shape = int(bursts), int(turn), len(arms[RUNGS.start][0]), payload
        if dimensions is None:
            dimensions = shape
        require(shape == dimensions, f"{name} incompatible schedule")
        yield seed, key, arms, payload
    require(len(profiles) >= 5, "fewer than five seeds")  # SPEC minimum per cell
    require(len({frozenset(v) for v in profiles.values()}) == 1, "unpaired profiles")


class Pool:
    """Keep only totals and the three per-seed sums needed for uncertainty."""

    def __init__(self):
        self.total = Scores()
        self.scheduled = 0
        self.counts = array("d")
        self.hits = array("d")
        self.losses = array("d")

    def add(self, scores, scheduled=0):
        self.total.merge(scores)
        self.scheduled += scheduled
        if scores.count:
            self.counts.append(scores.count)
            self.hits.append(scores.hits)
            self.losses.append(scores.loss)

    def se(self, sums, seeds):
        # Ratio of pooled totals. A seed without a forecast has zero residual,
        # but still belongs to the panel's finite-sample correction.
        if len(self.counts) < 2:
            return ""
        mean = math.fsum(sums) / self.total.count
        residuals = (y - mean * n for y, n in zip(sums, self.counts))
        return math.sqrt(seeds / (seeds - 1)) * math.hypot(*residuals) / self.total.count


class Profile:
    def __init__(self):
        self.seeds = 0
        self.acquired = {}
        self.scores = defaultdict(Pool)
        self.bins = defaultdict(Pool)

    def add(self, arms, key, writer):
        self.seeds += 1
        for r, *counts in acquisition(arms):
            prior = self.acquired.setdefault(r, [0] * len(counts))
            self.acquired[r] = [a + b for a, b in zip(prior, counts)]
        for s, t, total, scores, bins in pairs(arms, key, writer):
            self.scores[s, t].add(scores, total)
            for i, group in enumerate(bins):
                self.bins[s, t, i].add(group)

    def acquisition(self):
        for r, counts in sorted(self.acquired.items()):
            yield r, *counts

    def calibration(self):
        for (s, t), pool in sorted(self.scores.items()):
            yield (*summary_row(s, t, pool.scheduled, pool.total), len(pool.counts),
                   pool.se(pool.hits, self.seeds), pool.se(pool.losses, self.seeds))

    def reliability(self):
        for (s, t, i), pool in sorted(self.bins.items()):
            yield (*bin_row(s, t, i, pool.total), len(pool.counts), pool.se(pool.hits, self.seeds))


def reduce_panel(plan, partition, folder):
    groups = defaultdict(Profile)
    errors_path = folder / "confident_errors.csv"
    manifest_path = folder / "trajectories.csv"
    with errors_path.open("x", encoding="utf-8", newline="") as tails, \
            manifest_path.open("x", encoding="utf-8", newline="") as runs:
        errors = csv.writer(tails)
        errors.writerow(TAILS)
        manifest = csv.writer(runs)
        manifest.writerow((*KEY, "geometry", "split"))
        for _, key, arms, _ in trajectories(plan, partition):
            manifest.writerow((*key, "wide", partition))
            _, channel, snr, dial, bursts, turn = key
            profile = channel, float(snr), float(dial), int(bursts), int(turn)
            groups[profile].add(arms, key, errors)
    return groups


def write_table(folder, groups, partition, columns, rows):
    path = folder / (rows.__name__ + ".csv")
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow((*KEY[1:], "geometry", "split", "seeds", *columns))
        for profile, group in sorted(groups.items()):
            prefix = (*profile, "wide", partition, group.seeds)
            writer.writerows((*prefix, *row) for row in rows(group))


def report(plan, out, partition):
    require(not out.exists(), "output exists")
    with TemporaryDirectory(dir=out.parent) as tmp:
        folder = Path(tmp) / "report"
        folder.mkdir()
        groups = reduce_panel(plan, partition, folder)
        write_table(folder, groups, partition, ACQUISITION, Profile.acquisition)
        stats = (*CALIBRATION, "contributing", "observed_se", "loss_se")
        write_table(folder, groups, partition, stats, Profile.calibration)
        bins = (*RELIABILITY, "contributing", "observed_se")
        write_table(folder, groups, partition, bins, Profile.reliability)
        folder.rename(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--split", choices=("training", "selection", "confirmation"), required=True)
    args = parser.parse_args()
    try:
        report(args.plan, args.out, args.split)
    except (OSError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"replay_panel: {error}")


if __name__ == "__main__":
    main()
