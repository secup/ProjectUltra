"""Measure realized OFDM advantage after each forecast on paired training trajectories."""

import argparse
from bisect import bisect_left
from collections import defaultdict
import csv
from dataclasses import dataclass
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from typing import Optional

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import indices
from replay_coverage import Policy, choose, trajectories
from score_replay import HZ, RUNGS, WINDOW, require


# Six turns span about 127 s at the wide cadence (tools.md, burst_replay).
FOLLOW_UP = 6


@dataclass(frozen=True)
class Trial:
    seed: int
    forecast: Optional[float]
    future: tuple
    origin: int = 0
    n: int = 0


def trials(seed, turns, policy):
    # The controller forecast is frozen at b. Its 'following' is service at
    # b+1, including target misses even when the next source forecast is absent.
    by_source = defaultdict(list)
    for turn in turns:
        by_source[turn[0]].append(turn)
    for s, history in by_source.items():
        service = [turn[-1] for turn in history if turn[-1]]
        for _, b, n, _, eligible, rates, _ in history:
            choice = choose(policy, s, rates, eligible, n) if policy else 0
            for r in RUNGS:
                if r == s:
                    continue
                delta = rates[r] - rates[s] if rates else None
                future = tuple(actual[r] - actual[s] for actual in service[b:])
                row = Trial(seed, delta, future, b, n)
                yield s, r, "all", row
                yield s, r, "eligible" if eligible else "ineligible", row
                if delta is None:
                    continue
                if delta > 0 and (r < s or (r == s + 1 and eligible)):
                    yield s, r, "positive_screen", row
                if choice == r:
                    yield s, r, "selected", row


def classes(rows):
    # Cut once on the original forecasts, before looking at outcomes at any
    # lag. Inclusive nearest ranks keep equal magnitudes in the same bin.
    yield "all", rows
    magnitudes = sorted(abs(t.forecast) for t in rows if t.forecast is not None)
    cuts = [magnitudes[math.ceil(i * len(magnitudes) / 5) - 1]
            for i in range(1, 5)] if magnitudes else []
    groups = defaultdict(list, {f"q{i}": [] for i in range(1, 6)})
    for row in rows:
        x = row.forecast
        if x is not None:
            groups["ahead" if x > 0 else "behind" if x < 0 else "tie"].append(row)
            groups[f"q{1 + bisect_left(cuts, abs(x))}"].append(row)
    yield from sorted(groups.items())


def slopes(xx, xy, draws):
    # Resample sums, never individual turns or a mean of per-seed slopes.
    if not any(xx):
        return [None] * len(draws)
    values = []
    for draw in draws:
        norm = sum(map(xx.__getitem__, draw))
        values.append(sum(map(xy.__getitem__, draw)) / norm if norm else None)
    return values


def interval(values, supported):
    # Put undefined draws at the adverse end for each nearest-rank limit.
    observed = sorted(x for x in values if x is not None)
    missing = len(values) - len(observed)
    lower = math.ceil(.025 * len(values)) - 1 - missing
    upper = math.ceil(.975 * len(values)) - 1
    return (observed[lower] if supported and lower >= 0 else "",
            observed[upper] if supported and upper < len(observed) else "", missing)


def fit(paired, seeds, draws):
    blocks = defaultdict(lambda: [0.0, 0.0])
    for seed, x, y in paired:
        blocks[seed][0] += x * x
        blocks[seed][1] += x * y
    xx, xy = zip(*(blocks[s] for s in seeds))
    denom = math.fsum(xx)
    contributing = sum(value > 0 for value in xx)
    beta = math.fsum(xy) / denom if denom else ""
    if beta != "":
        require(math.isfinite(beta), "nonfinite slope")
    values = slopes(xx, xy, draws)
    low, high, missing = interval(values, contributing >= 2)
    return dict(contributing=contributing, beta=beta, low95=low, high95=high,
                undefined_draws=missing, draws=len(draws)), values


def curve(rows, seeds, seconds, draws, lags=None):
    if lags is None:
        lags = max(len(t.future) for t in rows)
    known = [t for t in rows if t.forecast is not None]
    total = 0.0
    cumulative = [0.0] * len(draws)
    supported = True
    for k in range(lags):
        paired = [(r.seed, r.forecast, r.future[k]) for r in known if len(r.future) > k]
        result, values = fit(paired, seeds, draws)
        beta = result["beta"]
        total = total + seconds * beta if total != "" and beta != "" else ""
        # Draw i uses the same seed multiset at every lag. Integrate its
        # full curve before taking quantiles. An absent slope stays absent.
        cumulative = [t + seconds * v if t is not None and v is not None else None
                      for t, v in zip(cumulative, values)]
        supported = supported and result["contributing"] >= 2
        low, high, missing = interval(cumulative, supported)
        n = len(paired)
        wins = sum(y > 0 for _, _, y in paired)
        losses = sum(y < 0 for _, _, y in paired)
        yield dict(lag=k + 1, lag_s=(k + 1) * seconds, seeds=len(seeds), scored=n,
                   missing=len(rows) - len(known), censored=len(known) - n,
                   wins=wins, ties=n - wins - losses, losses=losses,
                   forecast_Bps=math.fsum(x for _, x, _ in paired) / n if n else "",
                   realized_Bps=math.fsum(y for _, _, y in paired) / n if n else "",
                   **result, cumulative_s=total, cumulative_low95_s=low,
                   cumulative_high95_s=high, cumulative_undefined_draws=missing)


def collect(plan, policy, pair):
    groups = defaultdict(lambda: defaultdict(list))
    seeds = set()
    for seed, key, turns in trajectories(plan, "training"):
        _, channel, snr, dial, count, turn = key
        require(int(count) >= 2, "need at least two turns")
        profile = channel, float(snr), float(dial), int(count), int(turn)
        seeds.add(seed)
        for s, r, scope, row in trials(seed, turns, policy):
            if pair and (s, r) != pair:
                continue
            direction = "up" if r > s else "down"
            groups[profile][direction, scope].append(row)
    scopes = ("all", "eligible", "ineligible", "positive_screen")
    if policy:
        scopes += ("selected",)
    for series in groups.values():
        for direction in {d for d, _ in series}:
            for scope in scopes:
                series.setdefault((direction, scope), [])
    return sorted(seeds), groups


def fixed_origins(rows):
    # Keep valid post-fade forecasts even if a loss left the history short.
    return [r for r in rows if r.origin >= WINDOW - 1 and len(r.future) >= FOLLOW_UP
            and r.forecast is not None]


def strata(rows, primary):
    if primary:
        rows = fixed_origins(rows)
    yield "any", rows
    if primary:
        yield "full", [r for r in rows if r.n == WINDOW]
        yield "partial", [r for r in rows if r.n < WINDOW]


def table(groups, primary):
    for profile, series in sorted(groups.items()):
        for (direction, scope), rows in sorted(series.items()):
            for window, subset in strata(rows, primary):
                for label, group in classes(subset):
                    yield profile, (direction, scope, window, label), group


def write_curves(path, seeds, groups, draws, primary):
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        first = True
        for profile, labels, group in table(groups, primary):
            _, _, _, count, turn = profile
            lags = FOLLOW_UP if primary else count - 1
            for point in curve(group, seeds, turn / HZ, draws, lags):
                if first:
                    writer.writerow(("channel", "snr_db", "dial_hz", "bursts", "turn_samples",
                                     "direction", "scope", "window", "group", *point))
                    first = False
                writer.writerow((*profile, *labels, *point.values()))


def report(plan, out, policy=None, pair=None):
    require(not out.exists(), "output exists")
    require(not pair or (len(set(pair)) == 2 and all(r in RUNGS for r in pair)), "invalid pair")
    seeds, groups = collect(plan, policy, pair)
    draws = indices(len(seeds))
    with TemporaryDirectory(dir=out.parent) as tmp:
        folder = Path(tmp) / "report"
        folder.mkdir()
        write_curves(folder / "horizon_fixed.csv", seeds, groups, draws, True)
        write_curves(folder / "horizon.csv", seeds, groups, draws, False)
        with (folder / "settings.csv").open("x", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("split", "geometry", "source", "target", "horizon_s", "up_s",
                             "down_s", *(f"bound{i+1}_s" for i in range(WINDOW))))
            settings = ((policy.horizon, policy.up, policy.down, *policy.bounds)
                        if policy else ("",) * (3 + WINDOW))
            writer.writerow(("training", "wide", *(pair or ("", "")), *settings))
        folder.rename(out)


def main():
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("plan", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--pair", type=int, nargs=2, metavar=("SOURCE", "TARGET"))
    parser.add_argument("--horizon-s", type=float)
    parser.add_argument("--up-s", type=float)
    parser.add_argument("--down-s", type=float)
    parser.add_argument("--bounds-s", type=float, nargs=WINDOW)
    args = parser.parse_args()
    try:
        params = args.horizon_s, args.up_s, args.down_s, args.bounds_s
        policy = None
        if any(x is not None for x in params):
            require(None not in params, "incomplete policy")
            policy = Policy(args.horizon_s, args.up_s, args.down_s, tuple(args.bounds_s))
        report(args.plan, args.out, policy, tuple(args.pair) if args.pair else None)
    except (OSError, ValueError, OverflowError, csv.Error) as error:
        sys.exit(f"replay_horizon: {error}")


if __name__ == "__main__":
    main()
