"""A forecast is fixed before the first member being scored."""

import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_coverage import Policy
import replay_horizon
from replay_horizon import Trial, classes, curve, report, trials
from test_score_replay import RUNGS, erase, fixture, save


class Lag(unittest.TestCase):
    def setUp(self):
        self.seeds = list(range(2001, 2006))
        self.draws = [list(range(5))] * 40

    def results(self, rows, seconds=2):
        return list(curve(rows, self.seeds, seconds, self.draws))

    def test_fixed_forecasts_include_short_windows_after_loss(self):
        rates = {r: 2 * r for r in RUNGS}
        # Four observations by b=3 on one seed. A missed early burst on
        # the other delays the first full window by one turn.
        rows = []
        for seed, missed in ((2001, 0), (2002, 1)):
            turns = [(4, b, min(4, b + 1 - missed), True, True, {} if missed and b == 4 else rates,
                      rates if b < 11 else {}) for b in range(12)]
            rows.extend(t for s, r, scope, t in trials(seed, turns, None)
                        if r == 5 and scope == "all")
        fixed = replay_horizon.fixed_origins(rows)
        self.assertEqual([(r.seed, len(r.future)) for r in fixed],
                         [(2001, 8), (2001, 7), (2001, 6), (2002, 8), (2002, 6)])
        self.assertEqual([r.n for r in fixed], [4, 4, 4, 3, 4])
        points = list(curve(fixed, self.seeds, 1.5, self.draws, 6))
        self.assertEqual([(r["scored"], r["censored"]) for r in points], [(5, 0)] * 6)
        self.assertEqual(points[-1]["cumulative_s"], 9)

    def test_primary_curve_does_not_change_origins_when_lags_shorten(self):
        # A late negative outcome can affect the secondary estimate only.
        rows = [Trial(s, 1, (1,) * 6, 5, 3) for s in self.seeds]
        rows += [Trial(s, 1, (-1,), 10, 4) for s in self.seeds]
        profile = ("poor", 6, 7.3, 12, 72000)
        groups = {profile: {("up", "all"): rows}}
        with TemporaryDirectory() as temp:
            def read(primary):
                path = Path(temp) / f"{primary}.csv"
                replay_horizon.write_curves(path, self.seeds, groups, self.draws, primary)
                with path.open(encoding="utf-8", newline="") as stream:
                    return list(csv.DictReader(stream))
            full = read(True)
            a = [r for r in full if r["group"] == "all" and r["window"] == "any"]
            full_windows = [r for r in full if r["group"] == "all" and r["window"] == "full"]
            short = [r for r in full if r["group"] == "all" and r["window"] == "partial"]
            self.assertEqual([r["scored"] for r in full_windows], ["0"] * 6)
            self.assertEqual([r["scored"] for r in short], ["5"] * 6)
            b = [r for r in read(False) if r["group"] == "all"]
            self.assertEqual((len(a), len(b)), (6, 11))
            self.assertEqual(float(a[0]["beta"]), 1)
            self.assertEqual(float(b[0]["beta"]), 0)
            self.assertEqual(float(a[5]["cumulative_s"]), 9)
            self.assertEqual(float(b[5]["cumulative_s"]), 7.5)
            empty = [r for r in full if r["group"] == "q2" and r["window"] == "any"]
            self.assertEqual(len(empty), 6)
            self.assertTrue(all(r["scored"] == "0" and not r["beta"] for r in empty))

    def test_known_slopes_cumulative_seconds_and_censoring(self):
        # x = 2 per seed. The second observation has only one future.
        rows = [Trial(s, 2, (3, -1)) for s in self.seeds]
        rows += [Trial(s, 2, (1,)) for s in self.seeds]
        rows += [Trial(s, 100, ()) for s in self.seeds]
        a, b = self.results(rows)
        self.assertEqual([r["lag_s"] for r in (a, b)], [2, 4])
        self.assertEqual([r["scored"] for r in (a, b)], [10, 5])
        self.assertEqual([r["censored"] for r in (a, b)], [5, 10])
        self.assertEqual([r["forecast_Bps"] for r in (a, b)], [2, 2])
        self.assertEqual([r["realized_Bps"] for r in (a, b)], [2, -1])
        self.assertEqual([r["beta"] for r in (a, b)], [1, -.5])
        self.assertEqual([r["cumulative_s"] for r in (a, b)], [2, 1])
        self.assertEqual((b["low95"], b["high95"]), (-.5, -.5))

    def test_quintiles_expose_nonlinearity_and_keep_ties_together(self):
        rows = [Trial(s, -x, (-x*x,)) for s in self.seeds for x in range(1, 6)]
        groups = dict(classes(rows))
        self.assertEqual([self.results(groups[f"q{i}"])[0]["beta"] for i in range(1, 6)],
                         [1, 2, 3, 4, 5])
        total, = self.results(groups["all"])
        self.assertAlmostEqual(total["beta"], 225 / 55)
        self.assertEqual((total["wins"], total["ties"], total["losses"]), (0, 0, 25))

    def test_zero_forecast_ties_and_undefined_bootstraps(self):
        rows = [Trial(s, 0, (0, 0)) for s in self.seeds]
        tied, later = self.results(rows)
        self.assertEqual((tied["ties"], tied["beta"], later["cumulative_s"]), (5, "", ""))
        rows.append(Trial(2001, 1, (2,)))
        a, b = self.results(rows)
        self.assertEqual((a["beta"], a["contributing"], a["low95"]), (2, 1, ""))
        self.assertEqual((b["beta"], b["cumulative_s"]), ("", ""))
        self.draws = [[i] * 5 for i in range(5)] * 8
        rows.append(Trial(2002, 1, (3,)))
        first = self.results(rows)[0]
        self.assertEqual((first["undefined_draws"], first["low95"], first["high95"]), (24, "", ""))

    def test_forecast_sign_and_empty_quintiles(self):
        ahead, behind, tied, missing = [Trial(2001, x, (0,)) for x in (3, -2, 0, None)]
        groups = dict(classes([ahead, behind, tied, missing]))
        self.assertEqual((groups.get("ahead"), groups.get("behind"), groups.get("tie")),
                         ([ahead], [behind], [tied]))
        for inputs, first in (([ahead] * 5, 5), ([missing], 0)):
            repeated = dict(classes(inputs))
            self.assertTrue(all(f"q{i}" in repeated for i in range(1, 6)))
            self.assertEqual([len(repeated[f"q{i}"]) for i in range(1, 6)], [first, 0, 0, 0, 0])

    def test_screen_includes_deep_drops_and_excludes_zero_advantage(self):
        rates = dict.fromkeys(RUNGS, 10)
        rates[4] = 11
        turns = [(6, 0, 1, True, True, rates, {})]
        screen = [r for s, r, scope, t in trials(2001, turns, None) if scope == "positive_screen"]
        self.assertEqual(screen, [4])

    def test_later_lags_can_only_lose_contributing_seeds(self):
        rows = [Trial(s, 1, (1,) * i) for i, s in enumerate(self.seeds)]
        rows += [Trial(s, 0, (5,) * 4) for s in self.seeds]
        self.assertEqual([p["contributing"] for p in self.results(rows)], [4, 3, 2, 1])

    def test_a_weak_earlier_lag_suppresses_the_cumulative_limits(self):
        # Actual lag support can only decrease. Simulate a later recovery
        # to test that cumulative limits remember the unsupported prefix.
        rows = [Trial(s, 1, (1, 2)) for s in self.seeds]
        fit = replay_horizon.fit

        def one_seed_first(paired, seeds, draws):
            return fit(paired[:1] if paired[0][2] == 1 else paired, seeds, draws)

        with patch.object(replay_horizon, "fit", one_seed_first):
            a, b = self.results(rows)
        self.assertEqual((a["contributing"], b["contributing"]), (1, 5))
        self.assertEqual((b["low95"], b["high95"]), (2, 2))
        self.assertEqual((b["cumulative_low95_s"], b["cumulative_high95_s"]), ("", ""))

    def test_whole_seed_slope_interval_weights_each_cross_product(self):
        self.draws = [[i] * 5 for i in range(5)] * 8
        rows = [Trial(s, 1, (i,)) for i, s in enumerate(self.seeds)]
        rows.append(Trial(2001, 2, (-5,)))
        point, = self.results(rows)
        self.assertEqual(point["beta"], 0)
        self.assertEqual((point["low95"], point["high95"]), (-2, 4))

    def test_positive_climb_breaks_even_after_one_second_at_target(self):
        policy = Policy(3, 1, 0, (0, 0, 0, 0))
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 10, 5: 15})
        turns = [(4, 0, 1, True, True, rates, {})]
        scopes = {scope for s, r, scope, t in trials(2001, turns, policy) if r == 5}
        self.assertIn("positive_screen", scopes)
        self.assertNotIn("selected", scopes)

    def test_selection_and_lag_use_the_source_history_only(self):
        policy = Policy(3, 1, 1, (0, 0, 0, math.inf))
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 20, 5: 10, 6: 30, 7: 100})
        after = dict.fromkeys(RUNGS, 0)
        after.update({4: 3, 5: 5, 6: 1})
        # No evidence at b=1. Its realized service still counts at b=0.
        turns = [(5, 0, 1, True, True, rates, after),
                 (5, 1, 1, False, False, {}, {})]
        rows = list(trials(2001, turns, policy))
        selected = [(s, r, t) for s, r, scope, t in rows if scope == "selected"]
        self.assertEqual(selected, [(5, 6, Trial(2001, 20, (-4,), 0, 1))])
        self.assertIn((5, 4, "all", Trial(2001, 10, (-2,), 0, 1)), rows)
        self.assertIn((5, 7, "all", Trial(2001, 90, (-5,), 0, 1)), rows)
        self.assertIn((5, 6, "all", Trial(2001, None, (), 1, 1)), rows)
        self.assertIn((5, 6, "ineligible", Trial(2001, None, (), 1, 1)), rows)
        self.assertIn((5, 6, "eligible", Trial(2001, 20, (-4,), 0, 1)), rows)
        self.assertIn((5, 6, "positive_screen", Trial(2001, 20, (-4,), 0, 1)), rows)
        self.assertFalse(any(r == 7 and scope == "positive_screen" for _, r, scope, _ in rows))
        turns[0] = (5, 0, 1, True, False, rates, after)
        no_climb = list(trials(2001, turns, policy))
        self.assertIn((5, 4, "selected", Trial(2001, 10, (-2,), 0, 1)), no_climb)
        self.assertFalse(any(r > s and scope == "selected" for s, r, scope, _ in no_climb))
        self.assertFalse(any(r > s and scope == "positive_screen" for s, r, scope, _ in no_climb))

    def test_cumulative_interval_keeps_the_same_seed_draw_across_lags(self):
        self.draws = [[i] * 5 for i in range(5)] * 8
        rows = [Trial(s, 1, (i, 4-i)) for i, s in enumerate(self.seeds)]
        a, b = self.results(rows)
        self.assertEqual((a["low95"], a["high95"]), (0, 4))
        self.assertEqual((a["cumulative_low95_s"], a["cumulative_high95_s"]), (0, 8))
        # Every seed realizes exactly 8 cumulative seconds despite variable slopes.
        self.assertEqual((b["cumulative_low95_s"], b["cumulative_high95_s"]), (8, 8))
        self.assertEqual(b["cumulative_undefined_draws"], 0)

    def test_cumulative_interval_cannot_skip_an_empty_lag(self):
        rows = [Trial(s, 1, (1,)) for s in self.seeds]
        rows.append(Trial(2001, 0, (1, 0)))
        _, last = self.results(rows)
        self.assertEqual(last["cumulative_undefined_draws"], 40)
        self.assertEqual((last["cumulative_low95_s"], last["cumulative_high95_s"]), ("", ""))

    def test_paired_plan_keeps_losses_and_missing_forecasts_separate(self):
        with TemporaryDirectory() as temp:
            root = Path(temp)
            plan = root / "plan.csv"
            with plan.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.writer(stream)
                writer.writerow(("trajectory", "file"))
                for seed in self.seeds:
                    name = f"{seed}.csv"
                    save(root / name, sample(seed))
                    writer.writerow((seed, name))
            out = root / "out"
            # The reverse pair never beats the incumbent. Keep even an
            # empty direction/scope in the table for both reductions.
            _, reverse = replay_horizon.collect(plan, None, (5, 4))
            series, = reverse.values()
            self.assertEqual(series.get(("down", "positive_screen")), [])
            report(plan, out, Policy(3, 0, 0, (0, 0, 0, 0)), (4, 5))
            with (out / "horizon.csv").open(encoding="utf-8", newline="") as stream:
                data = list(csv.DictReader(stream))
            self.assertEqual({r["direction"] for r in data}, {"up"})
            a, b = [r for r in data if r["scope"] == r["group"] == "all"]
            self.assertEqual((a["missing"], a["censored"], a["scored"]), ("5", "5", "5"))
            self.assertEqual(float(a["beta"]), 1)
            self.assertAlmostEqual(float(b["beta"]), -.8)
            self.assertEqual([float(r["lag_s"]) for r in (a, b)], [1.5, 3])
            self.assertAlmostEqual(float(b["cumulative_s"]), .3)
            picked = [r for r in data if r["scope"] == "selected" and r["group"] == "all"]
            self.assertEqual([r["scored"] for r in picked], ["5", "5"])
            with self.assertRaisesRegex(ValueError, "output exists"):
                report(plan, out)


def sample(seed):
    for r in RUNGS:
        for b in range(3):
            for i in range(2):
                row = dict(fixture(r, b, i), seed=seed, turn_samples=72000, air_start=b * 72000)
                if r == 4:
                    row.update(p4=0, p5=1)
                    if b == 1:
                        erase(row)
                        row.update(descriptor=0, service=0)
                if r == 5 and b == 2:
                    row.update(accepted=0, service=0)
                yield row


if __name__ == "__main__":
    unittest.main()
