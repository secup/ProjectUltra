"""Pooled reliability uses the slots as observations and whole seeds as clusters."""

import csv
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_score_replay import RUNGS, erase, fixture, save, unavailable


PROGRAM = Path(__file__).with_name("replay_panel.py")


def expected_se(totals, sizes):
    # Direct ratio linearization by seed, including seeds with no forecast.
    n = len(sizes)
    mean = sum(totals) / sum(sizes)
    residuals = [y - mean * k for y, k in zip(totals, sizes)]
    return math.sqrt(n / (n - 1) * sum(x*x for x in residuals)) / sum(sizes)


class ReplayPanel(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)
        self.plan, self.out = self.root / "plan.csv", self.root / "out"
        self.files = []

    def add(self, seed, channel="poor", turn=48000):
        rows = []
        for r in RUNGS:
            for b in range(3):
                for i in range(2):
                    row = dict(fixture(r, b, i), seed=seed, channel=channel)
                    row.update(turn_samples=turn, air_start=b * turn)
                    if channel == "poor":
                        self.fade(row)
                    rows.append(row)
        name = f"{channel}-{seed}"
        path = save(self.root / (name + ".csv"), rows)
        self.files.append((name, path.name))

    @staticmethod
    def fade(row):
        # Seeds contribute 0,1,2,3,4 forecasts from rung 4. Only the last seed
        # loses target service, including two accepted fallback reads.
        n = row["seed"] - 2001
        slot = 2 * row["burst"] + row["slot"]
        if row["rung"] == 4 and slot >= n:
            erase(row)
        if row["rung"] == 5 and n == 4:
            if row["burst"] == 0:
                unavailable(row)
                row.update(descriptor=0, service=0)
            else:
                row.update(accepted=0, service=0)
        if row["rung"] == 6:
            row.update(p5=.999)
        if row["rung"] == 7 and n != 1:
            erase(row)

    def run_panel(self, error=""):
        with self.plan.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.writer(stream)
            writer.writerow(("trajectory", "file"))
            writer.writerows(self.files)
        result = subprocess.run([sys.executable, "-I", "-B", PROGRAM, self.plan, self.out,
                                 "--split", "training"], capture_output=True, text=True, timeout=30)
        if error:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
            self.assertFalse(self.out.exists())
        else:
            self.assertEqual(result.returncode, 0, result.stderr)

    def rows(self, name, **match):
        with (self.out / (name + ".csv")).open(encoding="utf-8", newline="") as stream:
            return [row for row in csv.DictReader(stream)
                    if all(row[k] == str(v) for k, v in match.items())]

    def test_unequal_denominators_and_lost_target(self):
        for seed in range(2001, 2006):
            self.add(seed)
            self.add(seed, "good")
        self.run_panel()
        poor, = self.rows("calibration", channel="poor", source=4, target=5)
        self.assertEqual((poor["seeds"], poor["contributing"]), ("5", "4"))
        self.assertEqual((poor["scored"], poor["unavailable"], poor["successes"]),
                         ("10", "20", "6"))
        self.assertEqual(float(poor["observed_rate"]), .6)
        sizes, hits = [0, 1, 2, 3, 4], [0, 1, 2, 3, 0]
        loss = [-x * math.log(.25) for x in hits]
        loss[-1] = -4 * math.log(.75)
        self.assertAlmostEqual(float(poor["log_loss"]), sum(loss) / 10)
        self.assertAlmostEqual(float(poor["observed_se"]), expected_se(hits, sizes))
        self.assertAlmostEqual(float(poor["loss_se"]), expected_se(loss, sizes))
        bins = self.rows("reliability", channel="poor", source=4, target=5)
        self.assertEqual([int(row["scored"]) for row in bins], [0, 10, 0, 0, 0])
        self.assertEqual(bins[0]["observed_se"], "")
        self.assertAlmostEqual(float(bins[1]["observed_se"]), expected_se(hits, sizes))
        self.assertLess(float(bins[1]["low95"]), .6)
        self.assertGreater(float(bins[1]["high95"]), .6)
        good, = self.rows("calibration", channel="good", source=4, target=5)
        self.assertEqual((good["scored"], good["successes"]), ("30", "30"))
        self.assertEqual(float(good["loss_se"]), 0)
        one, = self.rows("calibration", channel="poor", source=7, target=5)
        self.assertEqual((one["contributing"], one["loss_se"]), ("1", ""))

    def test_tail_losses_and_acquisition_are_kept(self):
        for seed in range(2001, 2006):
            self.add(seed)
        self.run_panel()
        acq, = self.rows("acquisition", rung=5)
        self.assertEqual((acq["scheduled"], acq["lost_descriptor"], acq["accepted"],
                          acq["service"]), ("30", "1", "26", "24"))
        tails = self.rows("confident_errors", source=6, target=5)
        self.assertEqual(len(tails), 6)
        self.assertEqual({r["seed"] for r in tails}, {"2005"})
        pair, = self.rows("calibration", source=6, target=5)
        self.assertEqual(pair["confident_misses"], "6")
        self.assertAlmostEqual(float(pair["confident_misses_loss"]),
                               sum(float(r["loss"]) for r in tails))
        self.assertEqual({row["seed"] for row in self.rows("trajectories")},
                         {str(s) for s in range(2001, 2006)})

    def test_no_partial_report_for_mixed_seeds_or_missing_profiles(self):
        for seed in range(2001, 2006):
            self.add(seed)
        self.add(2601)
        self.run_panel("outside training")
        self.files.pop()
        self.add(2001, "good")
        self.run_panel("unpaired profiles")

    def test_distinct_trajectory_names_cannot_duplicate_a_seed(self):
        for seed in range(2001, 2006):
            self.add(seed)
        self.files.append(("another-name", self.files[0][1]))
        self.run_panel("repeated seed/profile")

    def test_reject_different_schedule_before_publication(self):
        for seed in range(2001, 2005):
            self.add(seed)
        self.add(2005, turn=48001)
        self.run_panel("incompatible schedule")


if __name__ == "__main__":
    unittest.main()
