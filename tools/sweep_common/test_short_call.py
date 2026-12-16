#!/usr/bin/env python3
"""Short-call analysis on constructed outcomes only."""
import contextlib
import csv
import io
import os
import subprocess
import sys
import tempfile
import unittest
from fractions import Fraction
from unittest.mock import patch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, HERE)
import short_call as study  # noqa: E402

CASES = os.path.join(HERE, "short_call_cases.csv")


def report(rows):
    with contextlib.redirect_stdout(io.StringIO()) as out:
        study.analyze(rows, 12)
    return out.getvalue().splitlines()


def grid_rows(base):
    """Construct the protocol independently, with distinct seeds and both mixed-peer arms."""
    settings = [(ch, snr, 0, 0, "ptt", "none", (1, 1)) for ch, levels in (
        ("awgn", [-12, -6, 0, 10]), ("good", [-8, 0, 10]), ("moderate", [0, 10]), ("poor", [10]))
        for snr in levels]
    for channel in ("awgn", "good"):
        settings.extend([(channel, 0, 0, 0, "vox", "none", (1, 1)),
                         (channel, 0, 7.3, 100, "ptt", "none", (1, 1))])
        for mode in ("crossed", "two_callers", "two_calls", "shared_hash"):
            settings.append((channel, 0, 0, 0, "ptt", mode, (1, 1)))
    settings.extend(("awgn", 0, 0, 0, "ptt", "none", a) for a in ((1, 0), (0, 1)))
    names = ("awgn_m12 awgn_m6 awgn_0 awgn_10 good_m8 good_0 good_10 moderate_0 moderate_10 "
             "poor_10 vox_awgn_0 dial_awgn_0 crossed_awgn_0 twocallers_awgn_0 twocalls_awgn_0 "
             "sharedhash_awgn_0 vox_good_0 dial_good_0 crossed_good_0 twocallers_good_0 "
             "twocalls_good_0 sharedhash_good_0 mixed10_awgn_0 mixed01_awgn_0").split()
    rows = []
    for i, (ch, snr, dial, clock, keying, mode, arm) in enumerate(settings):
        for j in range(20):
            for call in range(1 if mode == "none" else 2):
                row = base._replace(cell=names[i], channel=ch, snr_db=snr, dial_hz=dial,
                                    clock_ppm=clock, keying=keying, contention=mode,
                                    seed=i * 20 + j, call=call)
                rows.extend([row, row._replace(caller_short=arm[0], callee_short=arm[1],
                                               time_s=6, short_done=int(arm == (1, 1)))])
    return rows


def write_rows(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(study.HEADER)
        for row in rows:
            writer.writerow(f"{float(x):.3f}" if isinstance(x, Fraction) else x for x in row)


def complete_sample(base, short):
    rows = grid_rows(base)
    # Moderate and Poor need top-ups. Contention traffic cannot fill those shortfalls.
    for i, r in enumerate(rows):
        if study.arm(r) == study.SHORT and r.contention == "none":
            rows[i] = r._replace(f3_reading=0.5, f3_named=224, f3_sent=224, f3_decoded=1,
                                 f4_reading=0.5, f4_named=224, f4_sent=224, f4_decoded=1)
    for ch, count in (("moderate", 20), ("poor", 40)):
        for j in range(count):
            rows.append(short._replace(cell=f"topup_{ch}_10", channel=ch, snr_db=10,
                                       seed=len(rows)))
    # The two Moderate cells have different sizes and opposite shifts. Weighting by trial
    # instead of cell would report a positive mean. File delivery here measures 4096 bytes.
    for r in list(rows):
        if r.seed % 20 or study.arm(r) == study.FULL or r.contention != "none" or study.top_up(r):
            continue
        count = 100 if r.cell in ("poor_10", "moderate_0", "good_0", "awgn_0") else 1
        for _ in range(count):
            a = r._replace(file_bytes=study.TRANSFER, seed=len(rows), time_s=32, burst1_named=0,
                           burst1_rung=4, burst1_decoded=1)
            full = a._replace(caller_short=0, callee_short=0, short_done=0, f3_reading=None,
                              f3_named=None, f3_sent=None, f3_decoded=None, f4_reading=None,
                              f4_named=None, f4_sent=None, f4_decoded=None)
            b = a._replace(time_s=64 if r.cell == "moderate_10" else 32,
                           burst1_named=r.short_done)
            rows.extend([full._replace(time_s=64 if r.cell == "moderate_0" else 32), b])
    return rows


class OutcomeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = study.read([CASES])
        cls.full, cls.short = [r for r in cls.rows if r.seed == 3]

    def test_csv_report(self):
        lines = report(self.rows)
        for q in ("Q3", "Q4", "Q5"):
            self.assertIn(q + " INCONCLUSIVE", lines)
        self.assertIn("Q3 awgn 3 INCONCLUSIVE 4 4 0.472871", lines)
        self.assertIn("Q4 awgn_0 none 3 0 0 1 6 1 7.5 2.25 0 0 1 7.5 2.25 1 3 1 -3 6 12", lines)
        self.assertIn("Q5 awgn INCONCLUSIVE 1 1 0.050000 1 512 512 512 14", lines)

    def test_message_burst_is_recorded_but_not_scored_as_a_transfer(self):
        full = self.full._replace(burst1_rung=1, burst1_named=0, burst1_decoded=1)
        short = self.short._replace(burst1_rung=2, burst1_named=1, burst1_decoded=1)
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "message.csv")
            write_rows(path, [short, full])
            rows = study.read([path])
            self.assertEqual([r.burst1_rung for r in rows], [1, 2])
            self.assertFalse(any(line.startswith("Q5") for line in report(rows)))
            write_rows(path, [full, short._replace(burst1_named=None)])
            with self.assertRaises(ValueError):
                study.read([path])

    def test_whole_report(self):
        rows = complete_sample(self.full, self.short)
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "grid.csv")
            write_rows(path, reversed(rows))
            result = subprocess.run([sys.executable, "-I", "-B", study.__file__, "--state", "12",
                                     path], text=True, capture_output=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        lines = result.stdout.splitlines()
        for q in ("Q3", "Q4", "Q5"):
            self.assertIn(q + " PASS", lines)
        self.assertIn("Q5 moderate PASS 100 100 0.970487 101 0 0 0 39", lines)

    def test_malformed_files(self):
        with open(CASES, encoding="utf-8") as file:
            header, first, *_ = file.readlines()
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "bad.csv")
            write_rows(path, [self.full, self.short._replace(file_bytes=4096)])
            with self.assertRaisesRegex(ValueError, "seed reused"):
                study.read([path])
            for bad in (first, header, header + first + first, header + "partial\n",
                        header.replace("file_bytes", "tool") + first,
                        header + first.replace(",256,", ",512,"),
                        header + first.replace(",1,6.000,", ",1,,"),
                        header + first.replace(",224,224,", ",224,,"),
                        header + first.replace("awgn_0", "good_0"),
                        header + first.replace("2.500", "nan"), header + first.replace("ptt", "x"),
                        header + first + first.replace("awgn_0", "other")):
                with open(path, "w", encoding="utf-8") as file:
                    file.write(bad)
                with self.assertRaises(ValueError):
                    study.read([path])

    def test_missing_pair_or_call(self):
        with self.assertRaises(ValueError):
            study.paired([self.full])
        with self.assertRaises(ValueError):
            study.paired([r for r in self.rows if r.seed == 6 and r.call == 0])

    def test_contention_keeps_each_arm_on_one_air(self):
        # Separate arms have separate run IDs. The two calls within one arm share a run,
        # even when their rows are read from different files.
        calls = [r for r in self.rows if r.seed == 6]
        with tempfile.TemporaryDirectory() as work:
            first = os.path.join(work, "first.csv")
            second = os.path.join(work, "second.csv")
            write_rows(first, [r for r in calls if r.call == 0])
            other = [r for r in calls if r.call == 1]
            write_rows(second, other)
            paired = study.paired(study.read([second, first]))
            self.assertEqual(len(paired["twocalls_awgn_0"][6]), 2)
            for arm in (study.FULL, study.SHORT):
                with self.subTest(arm=arm):
                    write_rows(second, [r._replace(run="retry") if study.arm(r) == arm else r
                                        for r in other])
                    with self.assertRaisesRegex(ValueError, "different runs"):
                        study.paired(study.read([first, second]))

    def test_code_order_and_topups(self):
        r = self.short
        rows = [r._replace(seed=i) for i in range(1, 60)]
        rows[0] = rows[0]._replace(f3_sent=336)
        extra = [r._replace(cell="topup_awgn_0", seed=i, f3_decoded=int(i == 60))
                 for i in (61, 60)]
        with contextlib.redirect_stdout(io.StringIO()) as out:
            study.code_choice(extra + rows[::-1])
        self.assertIn("Q3 awgn 3 PASS 59 60", out.getvalue())
        self.assertIn("Q3 awgn 4 PASS 60 60", out.getvalue())
        self.assertEqual(study.coverage([1] * 59, 60, 0.90).result, "INCONCLUSIVE")
        self.assertEqual(study.coverage([0] * 2 + [1] * 59, 60, 0.90).result, "FAIL")

    def test_delivery_gate(self):
        rows = grid_rows(self.full)
        for row in rows:
            study.validate(row)
        lines = report(rows)
        self.assertIn("Q4 PASS", lines)
        self.assertIn("Q4 primary lost 0 of 320 upper95 0.0093179794", lines)
        self.assertIn("Q4 primary mean_s low025 high975 state -3 -3 -3 36", lines)
        self.assertIn("Q4 INCONCLUSIVE", report(rows[:-2]))
        # A single lost message fails even when the paired times get faster on average.
        rows[1] = rows[1]._replace(delivered=0, time_s=1)
        self.assertIn("Q4 FAIL", report(rows))

    def test_exact_goodput_and_unequal_cells(self):
        r = self.short._replace(file_bytes=4096, time_s=study.seconds("17.103"))
        self.assertEqual(study.goodput(r), Fraction(32768000, 17103))
        self.assertEqual(study.goodput(r._replace(delivered=0)), 0)
        third = Fraction(1, 3)
        cells = [[third] * 7, [third * 2] * 3, [Fraction(-1)]]
        self.assertEqual(study.stats.stratified_paired_interval(cells, 0, 30), (0,) * 4)
        with self.assertRaises(ValueError):
            study.seconds("17.1031")

    def test_exact_tie_in_printed_seconds(self):
        # All draws are equal. Both binary subtraction and summing rounded cell means
        # can turn zero into a tiny negative number and incorrectly pass the speed gate.
        times = {"awgn_m6": ("12.000", "12.100"), "awgn_0": ("12.000", "12.700"),
                 "awgn_10": ("12.800", "12.000")}
        rows = []
        for r in grid_rows(self.full):
            seconds = times.get(r.cell, ("12", "12"))[study.arm(r) != study.FULL]
            rows.append(r._replace(time_s=seconds))
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "balanced.csv")
            write_rows(path, rows)
            lines = report(study.read([path]))
        self.assertIn("Q4 FAIL", lines)
        self.assertIn("Q4 primary mean_s low025 high975 state 0 0 0 36", lines)

    def test_central_interval_must_be_strictly_below_zero(self):
        rows = grid_rows(self.full)
        # The one-sided upper limit alone would accept this case. The central interval touches 0.
        boundary = study.stats.PairedMean(-2, -4, 0, -0.2)
        with patch.object(study.stats, "stratified_paired_interval", return_value=boundary):
            self.assertIn("Q4 FAIL", report(rows))

    def test_refuse_partial_output_and_state_overflow(self):
        # A later interval runs out of states after at least one table has been calculated.
        result = subprocess.run([sys.executable, "-I", "-B", study.__file__, "--state",
                                 str(study.stats.MASK_64), CASES], text=True, capture_output=True)
        self.assertEqual(result.returncode, 1)
        self.assertIn("state overflow", result.stderr)
        self.assertEqual(result.stdout, "")

    def test_contention_and_timeout(self):
        calls = [r for r in self.rows if r.seed == 6]
        calls[1] = calls[1]._replace(delivered=0, time_s=0)
        self.assertIn("Q4 FAIL", report(calls))
        calls[0] = calls[0]._replace(delivered=0, unintended_bytes=1)
        self.assertIn("Q4 FAIL", report(calls))
        calls[0] = calls[0]._replace(unintended_bytes=0, false_filesent=1)
        self.assertIn("Q4 FAIL", report(calls))
        self.assertEqual(study.capped(self.short._replace(time_s=315)), 300)
        self.assertEqual(study.capped(self.short._replace(delivered=0, time_s=1)), 300)

    def test_topup_budget(self):
        rows = [self.short._replace(cell="topup_awgn_0", seed=i) for i in range(1001)]
        with self.assertRaisesRegex(ValueError, "too many top-up"):
            study.code_choice(rows)

    def test_first_named_bursts(self):
        a, b = [r for r in self.rows if r.seed == 7]
        pairs = []
        for i in range(103):
            row = b._replace(seed=i, burst1_decoded=int(i >= 10), burst1_named=int(i != 0),
                             fallback=int(i == 1), short_done=int(i != 1))
            pairs.extend((a._replace(seed=i), row))
        pairs[1] = pairs[1]._replace(burst1_rung=None, burst1_named=None, burst1_decoded=None)
        self.assertTrue(any(line.startswith("Q5 awgn PASS 92 100 ") for line in report(pairs)))
        pairs[21] = pairs[21]._replace(burst1_decoded=0)
        self.assertTrue(any(line.startswith("Q5 awgn FAIL 91 100 ") for line in report(pairs)))


if __name__ == "__main__":
    unittest.main()
