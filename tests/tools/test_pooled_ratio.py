"""Paired whole-call rate ratios and their bootstrap limits."""

from itertools import product
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import report
from test_paired_calls import fixture, read, write


class ControllerRatio(unittest.TestCase):
    def compare(self, pairs):
        # Each entry gives the two elapsed times. A negative time marks failure.
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            for side, name in enumerate(("hold", "commands")):
                arm = root / name
                fixture(arm, name)
                row, = [r for r in read(arm / "summary.csv") if r["snr_db"] == "3"]
                write(arm / "summary.csv", [dict(row, seeds=len(pairs))])
                calls = [dict(cell=0, seed=seed, snr_db=3, elapsed_s=abs(pair[side]),
                              delivered_bytes=16 if pair[side] > 0 else 0)
                         for seed, pair in enumerate(pairs, 1001)]
                write(arm / "calls.csv", calls[::-1] if side else calls)
            report(root / "hold", root / "commands", root / "out", False, False)
            result, = read(root / "out" / "summary.csv")
            return result

    def test_seven_fast_successes_two_long_failures(self):
        row = self.compare([(2, 1)] * 7 + [(-10, -30)] * 2)
        self.assertAlmostEqual(float(row["mean_delta_bps"]), 7 * 64 / 9)
        self.assertAlmostEqual(float(row["pooled_ratio"]), 34 / 67)
        self.assertEqual(row["ratio_method"], "exact")
        self.assertEqual(int(row["ratio_draws"]), 9 ** 9)
        self.assertEqual(int(row["ratio_undefined"]), 2 ** 9)
        # Binomial success counts at the nearest ranks are four and nine.
        self.assertAlmostEqual(float(row["ratio_low95"]), 58 / 154)
        self.assertEqual(float(row["ratio_high95"]), 2)

    def test_exact_weights_match_every_ordered_draw(self):
        pairs = [(1, 2), (1, 2), (4, -5), (-2, 1), (3, 4)]
        row = self.compare(pairs)
        ratios = []
        for draw in product(pairs, repeat=5):
            a, b = zip(*draw)
            hits = sum(x > 0 for x in a)
            if hits:
                ratios.append(sum(x > 0 for x in b) * sum(map(abs, a)) /
                              (hits * sum(map(abs, b))))
        ratios.sort()
        self.assertEqual(int(row["ratio_undefined"]), 1)
        # All 3125 draws count. Put the undefined draw first for the
        # lower limit and last for the upper limit.
        self.assertEqual(float(row["ratio_low95"]), ratios[79 - 2])
        self.assertEqual(float(row["ratio_high95"]), ratios[3047 - 1])

    def test_zero_delivery_and_undefined_denominators(self):
        for pairs, point, missing in (([(-1, 2)] * 5, "", 5 ** 5),
                                      ([(-1, -2)] * 5, "", 5 ** 5),
                                      ([(1, 2)] + [(-1, -2)] * 4, "0.5", 4 ** 5)):
            row = self.compare(pairs)
            self.assertEqual(row["pooled_ratio"], point)
            self.assertEqual(int(row["ratio_undefined"]), missing)
            self.assertEqual(float(row["ratio_low95"]), 0)
            self.assertEqual(float(row["ratio_high95"]), math.inf)
        row = self.compare([(1, -2)] * 5)
        for key in ("pooled_ratio", "ratio_low95", "ratio_high95", "ratio_undefined"):
            self.assertEqual(float(row[key]), 0)

    def test_large_table_uses_matched_draws_and_keeps_undefined_mass(self):
        # Hold succeeds on four seeds. For k successes in a paired
        # draw, commands/hold = 10/k since each pair's times are 2:1.
        row = self.compare([(t if t <= 4 else -t, 2 * t) for t in range(1, 21)])
        self.assertEqual(row["ratio_method"], "splitmix64")
        self.assertEqual(int(row["ratio_draws"]), 10000)
        self.assertEqual(int(row["ratio_undefined"]), 108)
        self.assertEqual(float(row["pooled_ratio"]), 10 / 4)
        self.assertEqual(float(row["ratio_low95"]), 10 / 8)
        self.assertEqual(float(row["ratio_high95"]), 10 / 1)

    def test_proportional_times_and_repeated_pairs_stay_exact(self):
        row = self.compare([(t, 2 * t) for t in range(1, 21)])
        self.assertEqual(row["ratio_method"], "exact")
        for key in ("pooled_ratio", "ratio_low95", "ratio_high95"):
            self.assertEqual(float(row[key]), 0.5)
        row = self.compare([(1, 2)] * 10 + [(2, 1)] * 10)
        self.assertEqual(row["ratio_method"], "exact")
        self.assertEqual(int(row["ratio_draws"]), 20 ** 20)
        self.assertEqual(float(row["pooled_ratio"]), 1)
        self.assertAlmostEqual(float(row["ratio_low95"]), 26 / 34)
        self.assertAlmostEqual(float(row["ratio_high95"]), 34 / 26)


if __name__ == "__main__":
    unittest.main()
