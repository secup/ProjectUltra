"""Check next-turn surplus on the climbs selected by an explicit OFDM policy."""

import argparse
from collections import defaultdict
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import indices
from score_replay import KEY, RUNGS, WINDOW, decisions, load, require, split


@dataclass(frozen=True)
class Policy:
    horizon: float
    up: float
    down: float
    bounds: tuple

    def __post_init__(self):
        require(all(math.isfinite(x) and x >= 0 for x in (self.horizon, self.up, self.down)),
                "invalid horizon or cost")
        require(len(self.bounds) == WINDOW and all(x >= 0 for x in self.bounds),
                "need one nonnegative bound per evidence count")

    def surplus(self, s, r, rates):
        cost = self.up if r > s else self.down
        value = self.horizon * (rates[r] - rates[s]) - cost * rates[s]
        require(math.isfinite(value), "surplus overflow")
        return value


def choose(rule, s, rates, eligible, n):
    # OfdmController::choose on a fixed source: no previous failed climb.
    if not rates:
        return 0
    best, gain = 0, 0.0  # kNoRung: holding issues no command.
    for r in range(RUNGS.start, s):
        predicted = rule.surplus(s, r, rates)
        if predicted > gain:
            best, gain = r, predicted
    bound = rule.bounds[n - 1]
    if eligible and s + 1 in RUNGS and math.isfinite(bound):
        predicted = rule.surplus(s, s + 1, rates)
        scale = max(rates[s], rates[s + 1])
        if predicted - bound * scale > 0 and predicted > gain:
            return s + 1
    return best


def evaluate(rule, s, rates, after, n):
    predicted = rule.surplus(s, s + 1, rates) if rates else ""
    realized = rule.surplus(s, s + 1, after) if after else ""
    scale = max(rates[s], rates[s + 1]) if rates else ""
    if not rates or not after:
        return predicted, realized, "", scale, ""
    error = predicted - realized
    require(math.isfinite(error), "surplus error overflow")
    bound = rule.bounds[n - 1]
    covered = error <= bound * scale if math.isfinite(bound) else ""
    return predicted, realized, error, scale, covered


def lower(pairs, draws):
    # One resampled block is a seed with all its profiles, arms and turns.
    # Locate the lower 5% nearest rank even if some draws have no selected
    # climbs. Put those below every measured draw. Blank if rank unavailable.
    counts, hits = zip(*pairs)
    measured = []
    for draw in draws:
        total = sum(map(counts.__getitem__, draw))
        if total:
            measured.append(sum(map(hits.__getitem__, draw)) / total)
    missing = len(draws) - len(measured)
    rank = math.ceil(len(draws) / 20) - missing
    return (sorted(measured)[rank - 1] if rank > 0 else ""), missing


@dataclass
class Tally:
    available: int = 0
    incomplete: int = 0
    error: float = 0
    selected: int = 0
    censored: int = 0
    covered: int = 0
    selected_error: float = 0

    def add(self, chosen, error, covered):
        if error == "":
            self.incomplete += 1
            self.censored += chosen
            return
        self.available += 1
        self.error += error
        if chosen:
            self.selected += 1
            self.covered += covered
            self.selected_error += error


def summarize(blocks, rule):
    draws = indices(len(blocks))
    for n in range(1, WINDOW + 1):
        group = [blocks[seed][n] for seed in sorted(blocks)]
        counts = [(x.selected, x.covered) for x in group]
        selected = sum(x.selected for x in group)
        scored = sum(x.available for x in group)
        hits = sum(x.covered for x in group)
        low, missing = lower(counts, draws) if selected else ("", len(draws))
        yield (n, rule.bounds[n - 1], len(group), sum(x.selected > 0 for x in group),
               scored, sum(x.incomplete for x in group),
               sum(x.error for x in group) / scored if scored else "",
               selected, sum(x.censored for x in group),
               sum(x.selected_error for x in group) / selected if selected else "",
               hits, hits / selected if selected else "", low, missing, len(draws))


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
        yield seed, key, decisions(arms, payload, int(turn))
    require(len(profiles) >= 5, "fewer than five seeds")  # SPEC minimum per cell
    require(len({frozenset(v) for v in profiles.values()}) == 1, "unpaired profiles")


def audit(plan, partition, rule, writer):
    blocks = defaultdict(lambda: defaultdict(Tally))
    writer.writerow((*KEY, "source", "burst", "target", "n", "descriptor", "eligible", "choice",
                     "missing_forecast", "missing_future",
                     "predicted_bytes", "realized_bytes", "error_bytes", "scale_Bps", "covered"))
    for seed, key, turns in trajectories(plan, partition):
        counts = blocks[seed]
        for s, b, n, desc, eligible, rates, after in turns:
            if s + 1 not in RUNGS:
                continue
            move = choose(rule, s, rates, eligible, n) or s  # Label a hold by its source.
            prediction, actual, error, scale, covered = evaluate(rule, s, rates, after, n)
            selected = move == s + 1
            if rates:
                counts[n].add(selected, error, covered)
            writer.writerow((*key, s, b, s + 1, n, int(desc), int(eligible), move,
                             int(not rates), int(not after), prediction, actual, error, scale,
                             int(covered) if selected and after else ""))
    return blocks


def report(plan, out, partition, rule):
    require(not out.exists(), "output exists")
    with TemporaryDirectory(dir=out.parent) as tmp:
        folder = Path(tmp) / "report"
        folder.mkdir()
        with (folder / "climbs.csv").open("x", encoding="utf-8", newline="") as stream:
            blocks = audit(plan, partition, rule, csv.writer(stream))
        with (folder / "coverage.csv").open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("geometry", "split", "horizon_s", "up_s", "down_s",
                             "n", "bound_s", "seeds", "seeds_selected", "scored", "incomplete",
                             "mean_error_bytes", "selected_scored", "selected_incomplete",
                             "selected_mean_error_bytes", "covered", "coverage", "lower95",
                             "undefined_draws", "draws"))
            for row in summarize(blocks, rule):
                writer.writerow(("wide", partition, rule.horizon, rule.up, rule.down, *row))
        folder.rename(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--split", choices=("training", "selection", "confirmation"), required=True)
    parser.add_argument("--horizon-s", type=float, required=True)
    parser.add_argument("--up-s", type=float, required=True)
    parser.add_argument("--down-s", type=float, required=True)
    parser.add_argument("--bounds-s", type=float, nargs=WINDOW, required=True)
    args = parser.parse_args()
    try:
        rule = Policy(args.horizon_s, args.up_s, args.down_s, tuple(args.bounds_s))
        report(args.plan, args.out, args.split, rule)
    except (OSError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"replay_coverage: {error}")


if __name__ == "__main__":
    main()
