#!/usr/bin/env python3
"""lts_null and its report: the report's exact numbers, and the tool's tables read whole.

usage: test_summarize.py LTS_NULL
"""

import csv
import io
import math
import os
import random
import statistics
import subprocess
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import summarize  # noqa: E402

TOOL = None


class Numbers(unittest.TestCase):
    def test_the_rejection_count_keeps_the_tests_size(self):
        # README, False candidates: at 120 the size would be 2.82 %, over the 2.5 % registered.
        self.assertEqual(summarize.rejection_count(100000), 121)
        self.assertAlmostEqual(summarize.tail_at_least(120, 100000, 1e-3), 0.02817, places=5)
        self.assertAlmostEqual(summarize.tail_at_least(121, 100000, 1e-3), 0.02261, places=5)
        self.assertGreater(summarize.tail_at_least(120, 100000, 1e-3), summarize.ALPHA)
        self.assertLessEqual(summarize.tail_at_least(121, 100000, 1e-3), summarize.ALPHA)

    def test_the_decision_retains_at_119_and_120_and_rejects_at_121(self):
        self.assertFalse(summarize.rejected(119, 100000))
        self.assertFalse(summarize.rejected(120, 100000))
        self.assertTrue(summarize.rejected(121, 100000))

    def test_clopper_pearson_matches_its_closed_forms(self):
        self.assertAlmostEqual(summarize.clopper_pearson(0, 100)[1], 1 - 0.025 ** (1 / 100))
        self.assertAlmostEqual(summarize.clopper_pearson(10, 10)[0], 0.025 ** (1 / 10))
        low, high = summarize.clopper_pearson(5, 10)
        self.assertAlmostEqual(low, 0.187086, places=6)
        self.assertAlmostEqual(high, 0.812914, places=6)

    def test_resamples_bracket_the_mean(self):
        mean, low, high = summarize.resampled_mean([0] * 990 + [2] * 10, 2000, random.Random(1))
        self.assertAlmostEqual(mean, 0.02)
        self.assertLess(low, mean)
        self.assertGreater(high, mean)

    def test_constant_counts_and_probability_endpoints_do_not_draw(self):
        rng = random.Random(0)
        state = rng.getstate()
        self.assertEqual(summarize.binomial(8, 0, rng), 0)
        self.assertEqual(summarize.binomial(8, 1, rng), 8)
        self.assertEqual(summarize.binomial(0, 0.5, rng), 0)
        self.assertEqual(summarize.resampled_mean([2] * 100, 40, rng), (2, 2, 2))
        self.assertEqual(state, rng.getstate())

    def test_binomial_moments(self):
        # Six sampling errors. Var of the unbiased sample variance uses the fourth
        # central moment of a binomial, 3 v^2 + v (1 - 6 p q).
        draws = 20000
        for n, p in ((100000, 1e-5), (12, 0.5), (30, 0.9)):
            rng = random.Random(41)
            samples = [summarize.binomial(n, p, rng) for _ in range(draws)]
            v = n * p * (1 - p)
            fourth = 3 * v**2 + v * (1 - 6 * p * (1 - p))
            se = math.sqrt((fourth - (draws - 3) / (draws - 1) * v**2) / draws)
            self.assertAlmostEqual(statistics.mean(samples), n * p, delta=6 * math.sqrt(v / draws))
            self.assertAlmostEqual(statistics.variance(samples), v, delta=6 * se)

    def test_resampling_stream(self):
        # Two successive fair splits. Count leading zero bits to the next success.
        histogram = [(0, 4), (2, 2), (5, 2)]
        rng = random.Random(23)
        totals = [summarize.resampled_total(histogram, 8, rng) for _ in range(12)]
        self.assertEqual(totals, [26, 2, 9, 16, 9, 6, 6, 17, 22, 16, 27, 29])


class Registration(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.path = os.path.join(temp.name, "counts.csv")

    def write(self, groups):
        # Synthetic counts only. Each tuple stands for one seed's table.
        with open(self.path, "w", newline="") as handle:
            writer = csv.writer(handle)
            writer.writerow("geometry scene seed window starts false_per_window threshold "
                            "cfo_hz crossings retained reads max_statistic".split())
            for seed, width, budget, count in groups:
                for w in range(count):
                    writer.writerow(("wide", "white", seed, w, width, budget,
                                     0.32665 if width == 72961 else 0.32908, 0, 0, 0, 0, 0))

    def describe(self, registration=None):
        out = io.StringIO()
        plan = summarize.registration(registration) if registration else None
        summarize.report([self.path], 10, out, plan)
        return out.getvalue()

    def test_two_half_studies_make_no_verdict(self):
        self.write((seed, 72961 if seed < 78761 else 86305, 0.001, 1250)
                   for seed in range(78721, 78801))
        text = self.describe("78721-78800:1250:86305:0.001")
        self.assertEqual(text.count("50000 windows"), 2)
        self.assertIn("mixed starts", text)
        self.assertNotIn("claim P(read)", text)

    def test_registered_window_set(self):
        plan = "11-12:2:72961:0.001"
        first = (11, 72961, 0.001, 2)
        for last, reason in (((12, 72961, 0.001, 1), "1 window missing"),
                             ((13, 72961, 0.001, 2), "outside"),
                             ((12, 72961, 0.02, 2), "mixed budgets")):
            self.write([first, last])
            text = self.describe(plan)
            self.assertIn(reason, text)
            self.assertNotIn("claim P(read)", text)
        self.write([first, (12, 72961, 0.001, 2)])
        self.assertIn("not registered", self.describe())
        self.assertNotIn("claim P(read)", self.describe())
        self.assertNotIn("claim P(read)", self.describe("11-12:2:72961:0.002"))
        self.assertNotIn("claim P(read)", self.describe("11-12:2:86305:0.001"))
        self.assertEqual(self.describe(plan).count("claim P(read)"), 1)
        self.write([first, first])
        with self.assertRaisesRegex(ValueError, "twice"):
            self.describe(plan)

    def test_bad_registrations(self):
        for spec in ("1:1", "8-7:1:72961:0.001", "1-1:0:72961:0.001", "1-1:1:0:0.001",
                     "1-1:1:72961:nan", "1-1:1:72961:1", "1-1:1:72961:-1"):
            with self.assertRaises(ValueError):
                summarize.registration(spec)

    def test_mixed_thresholds_even_if_the_five_digit_labels_match(self):
        self.write([(11, 72961, 0.001, 1)])
        with open(self.path, "a", newline="") as handle:
            csv.writer(handle).writerow(("wide", "white", 12, 0, 72961, 0.001, 0.326651,
                                         0, 0, 0, 0, 0))
        text = self.describe("11-12:1:72961:0.001")
        self.assertIn("mixed thresholds", text)
        self.assertNotIn("claim P(read)", text)

    def test_the_command_line_requires_registration_for_a_verdict(self):
        self.write([(11, 72961, 0.001, 2)])
        command = [sys.executable, "-I", "-B", summarize.__file__, self.path, "--resamples", "10"]
        for args, expected in (([], False), (["--registered", "11-11:2:72961:0.001"], True)):
            result = subprocess.run(command + args, capture_output=True, text=True, check=True)
            self.assertEqual("claim P(read)" in result.stdout, expected)


class Tables(unittest.TestCase):
    def run_tool(self, folder, name, *args):
        path = os.path.join(folder, name)
        done = subprocess.run([TOOL, *args, "--outcomes", path], capture_output=True, text=True,
                              check=True)
        return path, done.stdout

    def test_two_scenes_are_reported_apart_and_silence_reads_nothing(self):
        with tempfile.TemporaryDirectory() as folder:
            white, said = self.run_tool(folder, "white.csv", "--seed", "41", "--windows", "2")
            self.assertIn("lts_null wide white seed 41: 2 windows at threshold 0.32908", said)
            with open(white, newline="") as file:
                row = next(csv.DictReader(file))
            self.assertEqual(row["starts"], "86305")
            self.assertEqual(float(row["false_per_window"]), 0.001)
            # Invert the two-symbol tail at 0.001 / (86,305 starts + 96 samples of support).
            # Check the table at full precision, independently of the rounded stdout label.
            self.assertAlmostEqual(float(row["threshold"]), 0.3290827180847843, places=11)
            silent, said = self.run_tool(folder, "silent.csv", "--seed", "41", "--windows", "1",
                                         "--geometry", "narrow", "--scene", "silence")
            self.assertIn("windows with crossings 0, retained 0, reads 0; largest statistic "
                          "0.00000", said)
            out = io.StringIO()
            summarize.report([white, silent], 100, out, summarize.registration("41-41:2:86305:0.001"))
            text = out.getvalue()
            self.assertIn("narrow silence: 1 windows, threshold", text)
            self.assertIn(f"wide white: 2 windows, threshold {float(row['threshold'])}", text)
            with open(silent, newline="") as file:
                narrow = next(csv.DictReader(file))
            self.assertEqual(narrow["starts"], "86305")
            self.assertAlmostEqual(float(narrow["threshold"]), 0.7975364170313131, places=11)
            self.assertIn("threshold 0.79754", said)
            self.assertIn("claim P(read) <= 0.001", text)
            self.assertEqual(text.count("REJECTED") + text.count("not rejected"), 1)
            with self.assertRaises(ValueError):
                summarize.report([white, white], 100, io.StringIO())


if __name__ == "__main__":
    TOOL = sys.argv.pop(1)
    unittest.main()
