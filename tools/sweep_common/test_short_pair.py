#!/usr/bin/env python3
"""Short-call question 2 with constructed counts and synthetic rows only."""
import csv
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_pair as study  # noqa: E402


def write(path, rows):
    with path.open("w", newline="", encoding="utf-8") as out:
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(study.HEADER)
        writer.writerows(rows)


def paired_rows():
    """At the AWGN limit, one extra discordant pair changes the verdict."""
    rows = []
    for j, channel in enumerate(("awgn", "good", "moderate", "poor")):
        for k, role in enumerate(("call", "answer")):
            start = 1070000 + 2000 * j + 1000 * k
            for i in range(1000):
                if j == 0:
                    n = 72 + k
                    third, sig = i < n, n <= i < 2 * n
                else:
                    third, sig = k == 0, k == 1
                rows.append(["v", "test", start + i, role, channel, -10 if j else -14,
                             336, int(sig), int(third)])
    return rows


class PairTests(unittest.TestCase):
    def test_sustained_crossing_and_rounding(self):
        # The crossings are -9.75, -9.25 and -9.70. The last must round up.
        self.assertEqual(study.choose({-10: 178, -8: 194}), (-10, "crossing"))
        self.assertEqual(study.choose({-10: 177, -8: 185}), (-9.5, "crossing"))
        self.assertEqual(study.choose({-10: 177, -8: 197}), (-9.5, "crossing"))
        self.assertEqual(study.choose({2: 176, 0: 184, -2: 176}), (None, "inconclusive"))
        self.assertEqual(study.choose({-2: 190, 0: 170, 2: 180}), (2, "crossing"))
        self.assertEqual(study.choose({-4: 178, -2: 181, 0: 177, 2: 185}), (0.5, "crossing"))
        self.assertEqual(study.choose({-4: 180, -2: 179, 0: 181, 2: 180}), (-1, "crossing"))
        self.assertEqual(study.choose({0: 180, 2: 180}), (0, "at_or_below"))
        self.assertEqual(study.choose({0: 179, 2: 177, -2: 179}), (None, "inconclusive"))
        self.assertEqual(study.choose({0: 189, 2: 184}), (0, "at_or_below"))

    def test_wrong_stream_and_incomplete_block(self):
        point = study.Block("answer", "poor", -0.5, 5, 1)
        good = ["r", "trial", "5", "answer", "poor", "-0.5", "336", "0", "1"]
        with tempfile.TemporaryDirectory() as work:
            path = Path(work) / "test.csv"
            write(path, [good])
            self.assertEqual(study.read([path], [point])[point][True, False], 1)
            for rows in ([], [good, good]):
                write(path, rows)
                with self.assertRaises(ValueError):
                    study.read([path], [point])
            for i, value in enumerate(["", "bad,cell", "4", "call", "good", "-0.5000000000000001",
                                       "224", "", "2"]):
                row = good.copy()
                row[i] = value
                write(path, [row])
                with self.subTest(index=i), self.assertRaisesRegex(ValueError, r"test\.csv:2:"):
                    study.read([path], [point])

    def test_complete_map_and_tango_direction(self):
        with tempfile.TemporaryDirectory() as work:
            fit, paired = Path(work) / "fit.csv", Path(work) / "pairs.csv"
            blocks = list(study.pilot_blocks())
            self.assertEqual(len(blocks), 41)
            self.assertEqual([b.first for b in blocks if b.db == 0],
                             [1062400, 1063600, 1065800, 1068000])
            # A failed top point leaves no SNR to validate, even with paired data.
            write(fit, (["f", "fit", b.first + i, "pilot", b.channel, b.db, 336, "", 0]
                        for b in blocks for i in range(200)))
            for validation in (None, [paired]):
                result = study.report([fit], validation)
                self.assertIn("Q2 poor INCONCLUSIVE", result)
                self.assertEqual(result[-1], "Q2 INCONCLUSIVE")
            write(fit, (["f", "fit", b.first + i, "pilot", b.channel, b.db, 336, "", 1]
                        for b in blocks for i in range(200)))
            plan = study.report([fit], None)
            self.assertIn("Q2 awgn -14 at_or_below 1070000 1071000", plan)
            self.assertIn("Q2 poor -10 at_or_below 1076000 1077000", plan)
            rows = paired_rows()
            write(paired, reversed(rows))
            lines = study.report([fit], [paired])
            self.assertEqual([line.split()[-1] for line in lines[-9:-5]],
                             ["PASS", "FAIL", "FAIL", "PASS"])
            self.assertEqual(lines[-1], "Q2 FAIL")
            write(paired, rows[:-1])
            result = subprocess.run([sys.executable, "-I", "-B", study.__file__,
                                     "--pilot", fit, "--paired", paired],
                                    capture_output=True, text=True)
            self.assertEqual(result.returncode, 1)
            self.assertIn("missing seed 1077999", result.stderr)
            self.assertFalse(result.stdout)


if __name__ == "__main__":
    unittest.main()
