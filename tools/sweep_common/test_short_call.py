#!/usr/bin/env python3
"""Short-call analysis on constructed outcomes only."""
import contextlib
import csv
import itertools
import io
import os
import subprocess
import sys
import tempfile
import unittest
from collections import Counter, defaultdict
from fractions import Fraction
from unittest.mock import patch

HERE = os.path.dirname(os.path.abspath(__file__))
sys.dont_write_bytecode = True
sys.path.insert(0, HERE)
import short_call as study  # noqa: E402
import short_plan as plan  # noqa: E402
from short_manifest import FULL, SHORT  # noqa: E402

CASES = os.path.join(HERE, "short_call_cases.csv")


def fixture_plan(rows):
    """Supply a plan for existing score fixtures. Roster tests use independent files."""
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(study.manifest.HEADER)
    for size, cell, seed in sorted({(r.file_bytes, r.cell, r.seed) for r in rows}):
        arms, calls = study.manifest.layout(size, cell)
        writer.writerow((size, cell, seed, 1, "+".join(f"{a}{b}" for a, b in arms), calls))
    out.seek(0)
    return out


def run_reader(work, path, rows, state=12):
    plan = os.path.join(work, "plan.csv")
    with open(plan, "w", encoding="utf-8", newline="") as file:
        file.write(fixture_plan(rows).read())
    return subprocess.run([sys.executable, "-I", "-B", study.__file__, "--state", str(state),
                           "--manifest", plan, path], text=True, capture_output=True)


def observations(rows):
    counts, named = defaultdict(list), Counter()
    plan.count_named(rows, counts, named)
    return counts, named


def report(rows):
    """Exercise individual decisions with incomplete, deliberately unregistered data."""
    messages = [r for r in rows if r.file_bytes == study.MESSAGE]
    transfers = [r for r in rows if r.file_bytes == study.TRANSFER]
    states = itertools.count(12)
    with contextlib.redirect_stdout(io.StringIO()) as out:
        if messages:
            print("Q3", study.code_choice(observations(messages)[0]))
            primary = [r for r in messages if not study.top_up(r)]
            print("Q4", study.delivery(study.paired(primary), states))
        if transfers:
            print("Q5", study.first_burst(study.paired(transfers), states))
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
                                               time_s=6, short_done=int(arm == (1, 1)),
                                               burst1_rung=1, burst1_named=int(arm == (1, 1)),
                                               burst1_decoded=1)])
    return rows


def write_rows(path, rows):
    with open(path, "w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(study.HEADER)
        for row in rows:
            if not row.delivered and row.time_s == 0:
                row = row._replace(time_s=None)
            writer.writerow(f"{float(x):.3f}" if isinstance(x, Fraction) else x for x in row)


def complete_sample(base, short):
    rows = grid_rows(base)
    # Moderate and Poor need top-ups. Contention traffic cannot fill those shortfalls.
    for i, r in enumerate(rows):
        if study.arm(r) == SHORT and r.contention == "none":
            rows[i] = r._replace(f3_reading=0.5, f3_named=224, f3_sent=224, f3_decoded=1,
                                 f4_reading=0.5, f4_named=224, f4_sent=224, f4_decoded=1)
    for ch, snr, count in (("moderate", 0, 20), ("poor", 10, 40)):
        for j in range(count):
            rows.append(short._replace(cell=f"topup_{ch}_{snr}", channel=ch, snr_db=snr,
                                       seed=len(rows)))
    # The two Moderate cells have different sizes and opposite shifts. Weighting by trial
    # instead of cell would report a positive mean. File delivery here measures 4096 bytes.
    for r in list(rows):
        if r.seed % 20 or study.arm(r) != SHORT or r.contention != "none" or study.top_up(r):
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


def topup_main(full, short, channel, offers):
    """Twenty trials in each eligible cell. Offers give each direction's named-224 count."""
    rows = []
    for r in grid_rows(full):
        if study.arm(r) != SHORT or r.contention != "none":
            continue
        if r.channel == channel:
            a, b = offers.get(r.cell, (0, 0))
            if r.seed % 20 >= max(a, b):
                rows.append(r)  # no short frames on this run
                continue
            x = 224 if r.seed % 20 < a else 336
            y = 224 if r.seed % 20 < b else 336
        else:
            x = y = 224
        rows.append(r._replace(f3_reading=short.f3_reading, f3_named=x, f3_sent=x, f3_decoded=1,
                               f4_reading=short.f4_reading, f4_named=y, f4_sent=y, f4_decoded=1))
    return rows


def choice(rows):
    with contextlib.redirect_stdout(io.StringIO()) as out:
        study.code_choice(observations(rows)[0])
    return out.getvalue()


class OutcomeTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = study.read([CASES])
        cls.full, cls.short = [r for r in cls.rows if r.seed == 3]

    def test_csv_report(self):
        lines = report(self.rows)
        for q in ("Q3", "Q4", "Q5"):
            self.assertIn(q + " INCONCLUSIVE", lines)
        # Three ordinary calls, both calls on a shared seed and the extra trial.
        self.assertIn("Q3 awgn 3 INCONCLUSIVE 6 6 0.606962", lines)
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
            lines = report(study.read([path]))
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
            for arm in (FULL, SHORT):
                with self.subTest(arm=arm):
                    write_rows(second, [r._replace(run="retry") if study.arm(r) == arm else r
                                        for r in other])
                    with self.assertRaisesRegex(ValueError, "different runs"):
                        study.paired(study.read([first, second]))

    def test_code_order_and_topups(self):
        # Frame 3 has room for only the first top-up, frame 4 needs both.
        offers = {"awgn_m12": (20, 20), "awgn_m6": (20, 20), "awgn_0": (19, 18)}
        rows = topup_main(self.full, self.short, "awgn", offers)
        rows[0] = rows[0]._replace(f3_sent=336)
        extra = [self.short._replace(cell="topup_awgn_m12", snr_db=-12, seed=i,
                                     f3_decoded=int(i == 2000)) for i in (2001, 2000)]
        lines = choice(extra + rows[::-1])
        self.assertIn("Q3 awgn 3 PASS 59 60", lines)
        self.assertIn("Q3 awgn 4 PASS 60 60", lines)
        self.assertEqual(study.coverage([1] * 59, 60, 0.90).result, "INCONCLUSIVE")
        self.assertEqual(study.coverage([0] * 2 + [1] * 59, 60, 0.90).result, "FAIL")

    def test_contention_can_fill_the_last_sample_before_a_topup(self):
        offers = {"awgn_m12": (20, 20), "awgn_m6": (20, 20), "awgn_0": (19, 19)}
        rows = topup_main(self.full, self.short, "awgn", offers)
        shared = self.short._replace(cell="twocalls_awgn_0", contention="two_calls", seed=1000)
        rows.extend([shared, shared._replace(call=1, f3_decoded=0),
                     self.short._replace(cell="topup_awgn_0", seed=2000, f3_decoded=0)])
        self.assertIn("Q3 awgn 3 PASS 60 60", choice(rows[::-1]))
        counts, named = observations(rows)
        self.assertEqual(len(counts["awgn", 3]), 62)
        self.assertNotIn((shared.cell, 3), named)

    def test_topup_uses_protocol_order_for_ties(self):
        # At equal counts -12 dB precedes 0 dB in the protocol, even with reversed input.
        offers = {"awgn_m12": (20, 20), "awgn_0": (20, 20)}
        rows = topup_main(self.full, self.short, "awgn", offers)
        extra = self.short._replace(cell="topup_awgn_m12", snr_db=-12, seed=2000)
        self.assertIn("Q3 awgn 3 INCONCLUSIVE 41 41", choice([extra] + rows[::-1]))
        self.assertEqual(plan.next_topup(*observations(rows[::-1])), "topup_awgn_m12")

    def test_topup_uses_both_counts_and_includes_missing_frames(self):
        offers = {"moderate_0": (20, 1), "moderate_10": (13, 14)}
        rows = topup_main(self.full, self.short, "moderate", offers)
        # A single direction favours 0. The sum favours 10, even with six no-frame runs.
        self.assertEqual(plan.next_topup(*observations(rows)), "topup_moderate_10")
        extra = self.short._replace(cell="topup_moderate_0", channel="moderate", seed=2000)
        high = extra._replace(cell="topup_moderate_10", snr_db=10)
        self.assertIn("Q3 moderate 4 INCONCLUSIVE 16 16", choice(rows + [high]))
        # All three observed runs at 0 named 224. The other 17 still count in the rate.
        offers = {"moderate_0": (3, 3), "moderate_10": (20, 1)}
        rows = topup_main(self.full, self.short, "moderate", offers)
        self.assertEqual(plan.next_topup(*observations(rows)), "topup_moderate_10")

    def test_topup_switches_only_when_a_direction_fills(self):
        # Frame 3 starts at 32 and frame 4 at 19. Both together favour 0 by 26 to 25.
        # After 28 more, only frame 4 needs runs. Its original 13 beats 6, even though
        # the 0 cell just supplied another 28 frames in each direction.
        offers = {"moderate_0": (20, 6), "moderate_10": (12, 13)}
        rows = topup_main(self.full, self.short, "moderate", offers)
        low = self.short._replace(cell="topup_moderate_0", channel="moderate")
        high = low._replace(cell="topup_moderate_10", snr_db=10)
        first = [low._replace(seed=2000 + i) for i in range(28)]
        last = [high._replace(seed=2100 + i) for i in range(13)]
        self.assertEqual(plan.next_topup(*observations(rows + first[:-1])), "topup_moderate_0")
        self.assertEqual(plan.next_topup(*observations(rows + first)), "topup_moderate_10")
        lines = choice(last[::-1] + first[::-1] + rows)
        for frame in (3, 4):
            self.assertIn(f"Q3 moderate {frame} PASS 60 60", lines)
        self.assertEqual(plan.next_topup(*observations(rows + first + last)), "topup_poor_10")

    def test_no_topup_after_all_directions_fill(self):
        rows = [r for r in complete_sample(self.full, self.short) if r.file_bytes == 256]
        self.assertIsNone(plan.next_topup(*observations(rows)))

    def test_unregistered_plan_has_no_verdict(self):
        with tempfile.TemporaryDirectory() as work:
            for state in (12, 1_093_000):
                result = run_reader(work, CASES, self.rows, state)
                self.assertEqual(result.returncode, 1)
                self.assertIn("validation stream", result.stderr)
                self.assertFalse(result.stdout)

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
            seconds = times.get(r.cell, ("12", "12"))[study.arm(r) != FULL]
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

    def test_delivery_boundary_and_short_burst_evidence(self):
        with tempfile.TemporaryDirectory() as work:
            path = os.path.join(work, "short.csv")
            for size in (256, 4096):
                good = self.short._replace(file_bytes=size, time_s="300.000")
                write_rows(path, [good])
                self.assertEqual(study.read([path])[0].time_s, 300)
                for change in (dict(time_s="300.001"), dict(time_s="0.000"),
                               dict(burst1_named=0), dict(burst1_rung=0), dict(burst1_rung=32),
                               dict(burst1_rung=None, burst1_named=None, burst1_decoded=None)):
                    write_rows(path, [good._replace(**change)])
                    with self.assertRaises(ValueError):
                        study.read([path])

    def test_contention_loss_is_reported_and_only_safety_is_scored(self):
        calls = grid_rows(self.full)
        i = next(i for i, r in enumerate(calls) if r.contention != "none" and study.arm(r) == SHORT)
        calls[i] = calls[i]._replace(delivered=0, time_s=0)
        lines = report(calls)
        self.assertIn("Q4 PASS", lines)
        self.assertTrue(any(line.startswith(f"Q4 {calls[i].cell} crossed 40 1 0 ") for line in lines))
        for change in (dict(unintended_bytes=1), dict(false_filesent=1)):
            unsafe = calls.copy()
            unsafe[i - 1] = calls[i - 1]._replace(**change)
            self.assertIn("Q4 FAIL", report(unsafe))
        self.assertEqual(study.capped(calls[i]), 300)

    def test_first_named_bursts(self):
        a, b = [r for r in self.rows if r.seed == 7]
        pairs = []
        for i in range(103):
            row = b._replace(seed=i, burst1_decoded=int(i >= 10), burst1_named=int(i != 0),
                             fallback=int(i == 1), short_done=int(i != 1))
            pairs.extend((a._replace(seed=i), row))
        pairs[1] = pairs[1]._replace(burst1_named=0)
        self.assertTrue(any(line.startswith("Q5 awgn PASS 92 100 ") for line in report(pairs)))
        pairs[21] = pairs[21]._replace(burst1_decoded=0)
        self.assertTrue(any(line.startswith("Q5 awgn FAIL 91 100 ") for line in report(pairs)))


if __name__ == "__main__":
    unittest.main()
