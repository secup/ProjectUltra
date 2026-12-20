#!/usr/bin/env python3
"""chirp_rows on constructed cells and outcomes (Codex on cut25 and on f134f2ec)."""
import csv
import os
import sys
import tempfile
import unittest
from collections import Counter
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import chirp_rows as reducer  # noqa: E402
import short_call as study  # noqa: E402

EDGE_30S = reducer.SAVED_S / 30.0


def cell(both=0, full_only=0, short_only=0, neither=0):
    return Counter(both=both, full_only=full_only, short_only=short_only, neither=neither)


def up(share):
    return reducer.table([(0, share)])[0][1]


def outcome(arm, seed, **fields):
    """One call's row of `arm`: frames 3 and 4 sent at 224, each decoded behind the arm's chirp;
    `fields` override any column."""
    f3, f4 = reducer.ARMS[arm]
    r = dict.fromkeys(study.HEADER + study.CHIRP_COLUMNS, "")
    r.update(cell="x", channel="good", snr_db="3", seed=str(seed), call="0", clock_ppm="0",
             f3_reading="3.5", f3_sent="224", f3_decoded="1", f3_chirp_reading="3.5",
             f3_keyed_at="300", f3_chirp=reducer.HEARD[f3], f4_reading="6.25", f4_sent="224",
             f4_decoded="1", f4_chirp_reading="6.25", f4_keyed_at="400",
             f4_chirp=reducer.HEARD[f4], forced_f3_chirp=f3, forced_f4_chirp=f4)
    r.update(fields)
    return r


class Shares(unittest.TestCase):
    def test_the_share_is_the_worst_cell_not_the_pool(self):
        small, large = cell(both=40), cell(both=159)
        out = reducer.shares({("3", "224", "good", 6): small, ("4", "224", "poor", 6): large})
        self.assertEqual(out["224"], ([(6, reducer.bound(small))], ""))
        self.assertAlmostEqual(reducer.bound(small), 1 - 0.05 ** (1 / 40))

    def test_a_good_low_bin_cannot_vouch_for_a_worse_series(self):
        # Codex's counterexample: frame 3 on Good clean from +3, frame 4 on Poor losing 10 of 40
        # at +6 and never measured lower. Poor's +6 sets the share; Short never pays.
        poor = cell(both=30, full_only=10)
        out = reducer.shares({("3", "224", "good", 3): cell(both=200),
                              ("4", "224", "poor", 6): poor})
        self.assertEqual(out["224"], ([(6, reducer.bound(poor))], ""))
        self.assertIsNone(reducer.pays_from(reducer.table(out["224"][0]), 30.0))

    def test_a_series_whose_loss_rises_with_the_reading_certifies_nothing(self):
        out = reducer.shares({("3", "224", "good", 3): cell(both=200),
                              ("4", "224", "poor", 3): cell(both=40),
                              ("4", "224", "poor", 6): cell(both=30, full_only=10)})
        rows, why = out["224"]
        self.assertEqual(rows, [])
        self.assertIn("rising [('4', 'poor')]", why)

    def test_a_series_never_measured_leaves_its_code_full(self):
        out = reducer.shares({("3", "336", "good", 3): cell(both=300),
                              ("4", "336", "moderate", 3): cell(both=20, full_only=19)})
        rows, why = out["336"]
        self.assertEqual(rows, [])
        self.assertIn("unmeasured [('4', 'moderate')]", why)

    def test_a_thin_cell_casts_no_vote_in_a_measured_series(self):
        good = cell(both=300)
        out = reducer.shares({("3", "336", "good", 3): good,
                              ("3", "336", "good", 6): cell(both=20, full_only=19)})
        self.assertEqual(out["336"], ([(3, reducer.bound(good))], ""))

    def test_a_series_holds_its_lowest_bound_at_or_below_each_bin(self):
        low, thin, high = cell(both=200, full_only=2), cell(both=45), cell(both=600)
        self.assertGreater(reducer.bound(thin), reducer.bound(low))
        out = reducer.shares({("3", "224", "good", 3): low, ("3", "224", "good", 6): thin,
                              ("3", "224", "good", 9): high})
        b_low, b_high = reducer.bound(low), reducer.bound(high)
        self.assertEqual(out["224"][0], [(3, b_low), (6, b_low), (9, b_high)])
        self.assertEqual(reducer.table(out["224"][0]),
                         [(4.5, up(b_low)), (10.5 - 1e-6, up(b_low)), (10.5, up(b_high))])

    def test_the_worst_series_sets_each_bin(self):
        a, b = cell(both=100, full_only=1), cell(both=400)
        out = reducer.shares({("3", "224", "good", 3): a, ("4", "224", "moderate", 3): b,
                              ("4", "224", "moderate", 6): cell(both=900)})
        self.assertEqual(out["224"][0], [(3, reducer.bound(a)), (6, reducer.bound(a))])


class Table(unittest.TestCase):
    def test_a_plateau_keeps_its_right_end(self):
        # Bin 6's 4.1 % holds to 1e-6 dB before bin 9's edge: the chord rate's linear lookup
        # would draw from (4.5, 4.1 %) to (10.5, 0.5 %) never cuts under it.
        points = reducer.table([(3, 0.0401), (6, 0.0401), (9, 0.0049)])
        self.assertEqual(points, [(4.5, 0.041), (10.5 - 1e-6, 0.041), (10.5, 0.005)])
        start = reducer.pays_from(points, 30.0)
        self.assertGreaterEqual(start, 10.5 - 1e-6)
        self.assertLess(start, 10.5)

    def test_a_hundred_clean_pairs_do_not_pay_at_30_s(self):
        # The exact zero-event bound, 1 - 0.05^(1/100) = 2.951 %, is above 0.82 / 30 = 2.733 %.
        share = reducer.bound(cell(both=100))
        self.assertAlmostEqual(share, 1 - 0.05 ** (1 / 100))
        self.assertIsNone(reducer.pays_from(reducer.table([(3, share)]), 30.0))
        self.assertEqual(reducer.pays_from(reducer.table([(3, 0.0049)]), 30.0), 4.5)


class Pairing(unittest.TestCase):
    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def write(self, name, rows):
        path = self.root / name
        with open(path, "w", encoding="utf-8", newline="") as file:
            writer = csv.DictWriter(file, study.HEADER + study.CHIRP_COLUMNS, lineterminator="\n")
            writer.writeheader()
            writer.writerows(rows)
        return [path]

    def arms(self, ff=(), ss=(), fs=(), seeds=(1,)):
        """The three arms over `seeds`; ff/ss/fs: (seed, fields) overrides for that arm."""
        out = {}
        for arm, changes in (("ff", ff), ("ss", ss), ("fs", fs)):
            rows = {seed: outcome(arm, seed) for seed in seeds}
            for seed, fields in changes:
                rows[seed].update(fields)
            out[arm] = reducer.load(self.write(arm + ".csv", list(rows.values())), arm)
        return out

    def test_frame_3_pairs_fs_with_ss_and_frame_4_ff_with_fs(self):
        arms = self.arms(ff=[(1, {"f3_decoded": "0", "f3_chirp": ""})],
                         ss=[(1, {"f4_decoded": "0", "f4_chirp": ""})])
        all_cells, counts = reducer.paired(arms)
        self.assertEqual(all_cells[("3", "224", "good", 3)], Counter(both=1))
        self.assertEqual(all_cells[("4", "224", "good", 6)], Counter(both=1))
        self.assertEqual(counts, {"3": Counter(pairs=1), "4": Counter(pairs=1)})

    def test_a_frame_pairs_only_on_the_same_key_down_and_readings(self):
        arms = self.arms(seeds=(1, 2, 3, 4), fs=[(1, {"f4_decoded": "0", "f4_chirp": ""}),
                                                 (2, {"f4_keyed_at": "401"}),
                                                 (3, {"f4_chirp_reading": "6.5"}),
                                                 (4, {"f3_chirp_reading": "3.75"})])
        all_cells, counts = reducer.paired(arms)
        self.assertEqual(counts["4"], Counter(pairs=2, unaligned=2))
        self.assertEqual(all_cells[("4", "224", "good", 6)], Counter(full_only=1, both=1))
        self.assertEqual(counts["3"], Counter(pairs=3, unaligned=1))

    def test_another_arms_row_or_chirp_voids_the_input(self):
        with self.assertRaisesRegex(ValueError, "expected fs"):
            reducer.load(self.write("ff.csv", [outcome("ff", 1)]), "fs")
        with self.assertRaisesRegex(ValueError, "behind the other chirp"):
            reducer.load(self.write("fs.csv", [outcome("fs", 1, f4_chirp="F")]), "fs")

    def test_a_sent_frame_without_its_start_voids_the_input(self):
        # Two missing spans would read 0 in both arms and pass the equality.
        with self.assertRaisesRegex(ValueError, "frame 4 sent with no key-down start"):
            reducer.load(self.write("ff.csv", [outcome("ff", 1, f4_keyed_at="0")]), "ff")
        with self.assertRaisesRegex(ValueError, "frame 3 sent with no key-down start"):
            reducer.load(self.write("ff.csv", [outcome("ff", 1, f3_keyed_at="")]), "ff")

    def test_a_trial_counts_once_whatever_its_label(self):
        for fields in ({}, {"snr_db": "6"}, {"cell": "y"}):
            with self.assertRaisesRegex(ValueError, "repeated call or trial"):
                reducer.load(self.write("ff.csv", [outcome("ff", 1), outcome("ff", 1, **fields)]),
                             "ff")

    def test_the_arms_hold_the_same_calls_at_the_same_settings(self):
        with self.assertRaisesRegex(ValueError, "different calls"):
            reducer.paired(self.arms(seeds=(1, 2), ss=[(2, {"seed": "3"})]))
        arms = self.arms()
        del arms["fs"][next(iter(arms["fs"]))]
        with self.assertRaisesRegex(ValueError, "different calls"):
            reducer.paired(arms)
        with self.assertRaisesRegex(ValueError, "radio settings differ"):
            reducer.paired(self.arms(fs=[(1, {"clock_ppm": "50"})]))


if __name__ == "__main__":
    unittest.main()
