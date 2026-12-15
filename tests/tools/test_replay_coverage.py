"""Selection-aware coverage over seed blocks, using synthetic probabilities only."""

import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from replay_coverage import Policy, choose, evaluate, lower, report
from test_score_replay import RUNGS, fixture, save


# Illustrative inputs for arithmetic tests only.
RULE = Policy(3, 1, 2, (0, 0, 0, math.inf))


class Rule(unittest.TestCase):
    def test_drop_competition_and_strict_ties(self):
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 25, 5: 4, 6: 8})
        self.assertEqual(choose(RULE, 5, rates, True, 1), 4)
        rates[4] = 16  # Both surpluses are 4 bytes. The earlier drop wins.
        self.assertEqual(choose(RULE, 5, rates, True, 1), 4)
        rates[4] = 3
        self.assertEqual(choose(RULE, 5, rates, True, 1), 6)
        self.assertEqual(choose(RULE, 5, rates, False, 1), 0)
        self.assertEqual(choose(RULE, 5, rates, True, 4), 0)
        self.assertEqual(choose(RULE, 5, {}, True, 0), 0)
        rates[6] = 6  # A zero surplus holds.
        self.assertEqual(choose(RULE, 5, rates, True, 1), 0)

    def test_switch_consumes_time_at_the_destination_rate(self):
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 12, 5: 4, 6: 6})
        # Over three seconds, both moves break even with holding at 4 B/s:
        # the drop leaves one second at 12 B/s, the climb two at 6 B/s.
        self.assertEqual(RULE.surplus(5, 4, rates), 0)
        self.assertEqual(RULE.surplus(5, 6, rates), 0)
        self.assertEqual(choose(RULE, 5, rates, True, 1), 0)
        rates[6] = 7
        self.assertEqual(choose(RULE, 5, rates, True, 1), 6)

    def test_drop_must_strictly_improve_on_hold_or_an_earlier_drop(self):
        free = Policy(3, 1, 0, RULE.bounds)
        rates = dict.fromkeys(RUNGS, 3)
        self.assertEqual(choose(free, 5, rates, True, 1), 0)
        rates[4] = rates[5] = 8
        self.assertEqual(choose(free, 6, rates, True, 1), 4)

    def test_bound_and_zero_or_tiny_incumbent(self):
        policy = Policy(1, 0, 0, (.5, .4, 0, math.inf))
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 5, 5: 10})
        self.assertEqual(choose(policy, 4, rates, True, 1), 0)
        self.assertEqual(choose(policy, 4, rates, True, 2), 5)
        rates[4] = rates[5] = 0
        self.assertEqual(choose(policy, 4, rates, True, 4), 0)
        rates[5] = 1e-200
        self.assertEqual(choose(policy, 4, rates, True, 3), 5)
        rates[4] = 1e-202
        self.assertEqual(choose(policy, 4, rates, True, 3), 5)

    def test_predicted_minus_realized_costs_and_censoring(self):
        # Forecast 3*(20-10) - 20 = 10. Realized 3*(14-8) - 14 = 4.
        rule = Policy(3, 1, 2, (.3, .25, 0, 0))
        rates = dict.fromkeys(RUNGS, 0)
        rates.update({4: 10, 5: 20})
        after = {4: 8, 5: 14}
        self.assertEqual(evaluate(rule, 4, rates, after, 1), (10, 4, 6, 20, True))
        self.assertEqual(evaluate(rule, 4, rates, after, 2)[-1], False)
        self.assertEqual(evaluate(rule, 4, rates, {}, 1), (10, "", "", 20, ""))
        self.assertEqual(evaluate(rule, 4, {}, after, 0), ("", 4, "", "", ""))

    def test_no_vote_and_empty_draws_are_visible(self):
        draws = [[0, 0], [0, 1], [1, 0], [1, 1]]
        self.assertEqual(lower([(2, 1), (0, 0)], draws), ("", 1))
        self.assertEqual(lower([(2, 1), (3, 3)], draws), (.5, 0))
        self.assertEqual(lower([(0, 0), (0, 0)], draws), ("", 4))

    def test_refuse_invalid_parameters(self):
        for args in ((-1, 1, 1, RULE.bounds), (math.inf, 1, 1, RULE.bounds),
                     (1, -1, 0, RULE.bounds), (1, 1, math.nan, RULE.bounds),
                     (1, 1, 0, (0, 0)), (1, 1, 0, (0, math.nan, 0, 0))):
            with self.subTest(args=args), self.assertRaises(ValueError):
                Policy(*args)


class Panel(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root / "out"
        self.panel = self.root / "plan.csv"
        self.rows = []

    def add(self, seed, channel="good", lost_head=False):
        # Only source 4 can win a climb. The target goes silent next turn.
        path = self.root / f"{seed}-{channel}.csv"
        rows = []
        for r in RUNGS:
            for b in range(3):
                for i in range(2):
                    row = dict(fixture(r, b, i), seed=seed, channel=channel)
                    row.update({f"p{t}": int(r == t or (r, t) == (4, 5)) for t in RUNGS})
                    if r == 4:
                        row.update(p4=0)
                    if r == 5 and b == 1:
                        row.update(accepted=0, service=0)
                    if lost_head and r == 4 and b == 1:
                        row.update(descriptor=0, service=0, valid=0)
                        row.update({f"p{t}": "" for t in RUNGS})
                    rows.append(row)
        save(path, rows)
        self.rows.append((path.stem, path.name))

    def score(self):
        with self.panel.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("trajectory", "file"))
            writer.writerows(self.rows)
        report(self.panel, self.out, "training", RULE)

    def test_resample_profiles_together_and_keep_last_climb_separate(self):
        for seed in range(2001, 2006):
            for channel in ("good", "poor"):
                self.add(seed, channel)
        self.score()
        with (self.out / "coverage.csv").open(encoding="utf-8", newline="") as stream:
            a, b, last, empty = list(csv.DictReader(stream))
        self.assertEqual((a["seeds"], a["selected_scored"], a["covered"]), ("5", "10", "0"))
        self.assertEqual([r["seeds_selected"] for r in (a, b, last, empty)], ["5", "5", "0", "0"])
        self.assertEqual((a["coverage"], a["lower95"]), ("0.0", "0.0"))
        self.assertEqual(b["selected_scored"], "10")
        self.assertEqual((last["selected_incomplete"], last["selected_scored"]), ("10", "0"))
        self.assertEqual((last["coverage"], empty["lower95"]), ("", ""))

    def test_missing_forecast_and_missing_future_are_independent(self):
        for seed in range(2001, 2006):
            self.add(seed)
            path = self.root / self.rows[-1][1]
            with path.open(encoding="utf-8", newline="") as stream:
                rows = list(csv.DictReader(stream))
            for row in rows:
                if row["burst"] == "0" and row["rung"] == "4":
                    row.update(anchor=0, descriptor=0, read_rung="", reported=0,
                               valid=0, service=0, accepted=0)
                    row.update({f"{k}{r}": "" for k in ("i", "p", "z") for r in RUNGS})
            with path.open("w", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, rows[0].keys())
                writer.writeheader()
                writer.writerows(rows)
        self.score()
        with (self.out / "climbs.csv").open(encoding="utf-8", newline="") as stream:
            rows = list(csv.DictReader(stream))
        self.assertEqual(sum(int(r["missing_forecast"]) for r in rows), 5)
        self.assertEqual(sum(int(r["missing_future"]) for r in rows), 45)
        self.assertEqual(sum(r["covered"] != "" for r in rows), 5)
        self.assertEqual({r["choice"] for r in rows if r["missing_forecast"] == "1"}, {"4"})
        with (self.out / "coverage.csv").open(encoding="utf-8", newline="") as stream:
            by_n = list(csv.DictReader(stream))
        self.assertEqual(sum(int(r["scored"]) + int(r["incomplete"]) for r in by_n), 130)

    def test_missing_forecast_with_previous_evidence_is_excluded(self):
        # A lost descriptor holds the accumulated window at n=1, but offers no forecast.
        for seed in range(2001, 2006):
            self.add(seed, lost_head=True)
        self.score()
        with (self.out / "coverage.csv").open(encoding="utf-8", newline="") as stream:
            first = next(csv.DictReader(stream))
        self.assertEqual((first["scored"], first["incomplete"]), ("45", "0"))

    def test_refuse_four_paired_seeds(self):
        for seed in range(2001, 2005):
            self.add(seed)
        with self.assertRaisesRegex(ValueError, "five seeds"):
            self.score()
        self.assertFalse(self.out.exists())

    def test_refuse_smoke_mixed_and_incomplete_panels(self):
        for seed in range(2001, 2006):
            self.add(seed)
        for seed in (1071, 2601):
            self.add(seed)
            with self.assertRaises(ValueError):
                self.score()
            self.rows.pop()
        self.rows.append(("repeat", self.rows[0][1]))
        with self.assertRaises(ValueError):
            self.score()
        self.rows.pop()
        self.add(2001, "poor")
        with self.assertRaises(ValueError):
            self.score()
        self.assertFalse(self.out.exists())


if __name__ == "__main__":
    unittest.main()
