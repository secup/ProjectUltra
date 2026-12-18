#!/usr/bin/env python3
"""lts_null and its report: the report's exact numbers, and the tool's tables read whole.

usage: test_summarize.py LTS_NULL
"""

import io
import os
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
        import random
        mean, low, high = summarize.resampled_mean([0] * 990 + [2] * 10, 2000, random.Random(1))
        self.assertAlmostEqual(mean, 0.02)
        self.assertLess(low, mean)
        self.assertGreater(high, mean)


class Tables(unittest.TestCase):
    def run_tool(self, folder, name, *args):
        path = os.path.join(folder, name)
        done = subprocess.run([TOOL, *args, "--outcomes", path], capture_output=True, text=True,
                              check=True)
        return path, done.stdout

    def test_two_scenes_are_reported_apart_and_silence_reads_nothing(self):
        with tempfile.TemporaryDirectory() as folder:
            white, said = self.run_tool(folder, "white.csv", "--seed", "78721", "--windows", "2")
            self.assertIn("lts_null wide white seed 78721: 2 windows at threshold 0.32665", said)
            silent, said = self.run_tool(folder, "silent.csv", "--seed", "78721", "--windows", "1",
                                         "--geometry", "narrow", "--scene", "silence")
            self.assertIn("windows with crossings 0, retained 0, reads 0; largest statistic "
                          "0.00000", said)
            out = io.StringIO()
            summarize.report([white, silent], 100, out)
            text = out.getvalue()
            self.assertIn("narrow silence: 1 windows, threshold 0.79248", text)
            self.assertIn("wide white: 2 windows, threshold 0.32665", text)
            self.assertIn("claim P(read) <= 0.001", text)
            self.assertEqual(text.count("REJECTED") + text.count("not rejected"), 1)
            with self.assertRaises(ValueError):
                summarize.report([white, white], 100, io.StringIO())


if __name__ == "__main__":
    TOOL = sys.argv.pop(1)
    unittest.main()
