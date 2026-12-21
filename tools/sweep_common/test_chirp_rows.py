#!/usr/bin/env python3
"""chirp_rows on constructed cells and outcomes (Codex on cut25, f134f2ec and d36cf9aa)."""
import contextlib
import csv
import io
import math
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

EDGE = reducer.SAVED_S / 30.0
UNSENT4 = dict.fromkeys((f"f4_{c}" for c in reducer.FRAME_COLUMNS), "")
SERIES = [(frame, ch) for frame in reducer.FRAMES for ch in reducer.CHANNELS]


def cell(both=0, full_only=0, short_only=0, neither=0):
    return Counter(both=both, full_only=full_only, short_only=short_only, neither=neither)


def every_series(code="224", **bins):
    """{cell key: counts}: each registered series given the same cell at each bin ("b3" = +3)."""
    return {(f, code, ch, int(b[1:].replace("m", "-"))): c
            for b, c in bins.items() for f, ch in SERIES}


def outcome(arm, seed, **fields):
    """One call's row of `arm`: frames 3 and 4 sent at 224, each decoded behind the arm's chirp;
    `fields` override any column."""
    f3, f4 = reducer.ARMS[arm]
    r = dict.fromkeys(study.HEADER + study.CHIRP_COLUMNS, "")
    r.update(cell="x", channel="good", snr_db="3", seed=str(seed), call="0", clock_ppm="0",
             f3_reading="3.5", f3_named="224", f4_named="224", f3_sent="224", f3_decoded="1",
             f3_chirp_reading="3.5",
             f3_keyed_at="300", f3_chirp=reducer.HEARD[f3], f4_reading="6.25", f4_sent="224",
             f4_decoded="1", f4_chirp_reading="6.25", f4_keyed_at="400",
             f4_chirp=reducer.HEARD[f4], forced_f3_chirp=f3, forced_f4_chirp=f4)
    r.update(fields)
    return r


class Certify(unittest.TestCase):
    def test_clean_series_certify_from_the_lowest_passed_bins_upper_edge(self):
        row, why = reducer.certify(every_series(b3=cell(both=300), b6=cell(both=600)), "224",
                                   EDGE)
        self.assertEqual(row, (4.5, reducer.rounded_up(reducer.bound(cell(both=300)))))
        self.assertEqual(why, "")

    def test_a_series_with_no_aligned_pair_leaves_its_code_full(self):
        # Codex: five series clean at +3 and Poor's frame 4 absent returned a row that paid.
        five = {k: c for k, c in every_series(b3=cell(both=200)).items()
                if (k[0], k[2]) != ("4", "poor")}
        row, why = reducer.certify(five, "224", EDGE)
        self.assertIsNone(row)
        self.assertIn("unsupported [('4', 'poor')]", why)

    def test_only_forty_pairs_cover_the_last_series(self):
        for n, covered in ((0, False), (1, False), (39, False), (40, False), (110, True)):
            cells = every_series(b3=cell(both=300))
            cells[("4", "224", "poor", 3)] = cell(both=n)
            row, _ = reducer.certify(cells, "224", EDGE)
            # 40 clean pairs cover the series, but their bound (7.2 %) fails the edge.
            self.assertEqual(row is not None, covered, n)
        cells = every_series(b3=cell(both=300))
        cells[("4", "224", "poor", 3)] = cell(both=40)
        self.assertEqual(reducer.certify(cells, "224", EDGE), (None, "bin +3 fails"))
        cells[("4", "224", "poor", 3)] = cell(both=39)
        self.assertIn("unsupported", reducer.certify(cells, "224", EDGE)[1])

    def test_the_walk_stops_at_the_first_failing_bin(self):
        cells = every_series(b9=cell(both=600), b6=cell(both=300), b3=cell(both=190, full_only=10),
                             b0=cell(both=300))
        row, _ = reducer.certify(cells, "224", EDGE)
        self.assertEqual(row[0], 7.5)  # +3 fails: +0's clean cell is never reached

    def test_a_lucky_low_bin_cannot_certify_past_a_failing_one(self):
        # Codex's selection case: a clean +3 under a +6 that fails starts nothing.
        cells = every_series(b6=cell(both=107, full_only=3), b3=cell(both=110))
        self.assertEqual(reducer.certify(cells, "224", EDGE), (None, "bin +6 fails"))

    def test_the_walk_starts_at_the_highest_bin_every_series_supports(self):
        # Codex: all clean at +3, Good's frame 3 also at +9 and the other five at +6. The common
        # bins are {+3}: the walk starts there, not at +6, which Good's frame 3 lacks.
        cells = every_series(b3=cell(both=300))
        for f, ch in SERIES:
            cells[(f, "224", ch, 9 if (f, ch) == ("3", "good") else 6)] = cell(both=300)
        self.assertEqual(reducer.certify(cells, "224", EDGE)[0][0], 4.5)
        disjoint = every_series(b6=cell(both=300))
        del disjoint[("3", "224", "good", 6)]
        disjoint[("3", "224", "good", 3)] = cell(both=300)
        self.assertEqual(reducer.certify(disjoint, "224", EDGE),
                         (None, "no bin every series supports"))

    def test_a_thin_contrary_cell_above_stops_the_code(self):
        # Codex: 300 clean at +3 and 19 lost of 39 at +6 held the row indefinitely.
        cells = every_series(b3=cell(both=300))
        cells[("3", "224", "good", 6)] = cell(both=20, full_only=19)
        row, why = reducer.certify(cells, "224", EDGE)
        self.assertIsNone(row)
        self.assertIn("contrary [('3', 'good', 6)]", why)

    def test_the_share_is_a_price_floor_that_keeps_the_veto_at_any_retry(self):
        # Codex: 36 both and 3 lost at +6 in one series (thin, lower limit 2.13 %) passes the 30 s
        # veto, and the bounds alone (1.0 %) would still pay at 40 s, where the veto (0.82 / 40 =
        # 2.05 %) stops the code. The row's share carries that lower limit.
        cells = every_series(b3=cell(both=300))
        thin = cell(both=36, full_only=3)
        cells[("4", "224", "poor", 6)] = thin
        low = reducer.stats.clopper_pearson_lower(3, 39)
        self.assertAlmostEqual(low, 0.021294, places=6)
        row, _ = reducer.certify(cells, "224", EDGE)
        self.assertEqual(row, (4.5, reducer.rounded_up(low)))
        self.assertGreaterEqual(row[1] * 40.0, reducer.SAVED_S)  # Full at 40 s, as the veto says
        self.assertEqual(reducer.certify(cells, "224", reducer.SAVED_S / 40.0)[0], None)

    def test_a_floor_rounded_over_the_edge_says_full(self):
        # Codex: 14 lost of 312 at +6 in one series bounds below at 2.73286 %, under 0.82 / 30,
        # so the raw veto passes; the floor rounds to 2.74 %, which does not pay at 30 s.
        cells = every_series(b3=cell(both=300))
        cells[("4", "224", "poor", 6)] = cell(both=298, full_only=14)
        row, _ = reducer.certify(cells, "224", EDGE)
        self.assertEqual(row, (4.5, 0.0274))
        self.assertFalse(reducer.pays(row, 30.0))
        self.assertTrue(reducer.pays(row, 29.0))
        self.assertFalse(reducer.pays(None, 1.0))

    def test_a_retry_or_edge_that_is_not_finite_and_positive_is_refused(self):
        # Codex: with NaN every comparison fails, so the walk passed 100 clean pairs it refuses
        # at 30 s.
        cells = every_series(b3=cell(both=100))
        self.assertIsNone(reducer.certify(cells, "224", EDGE)[0])
        for bad in (math.nan, math.inf, -math.inf, 0.0, -30.0):
            with self.assertRaises(ValueError, msg=bad):
                reducer.certify(cells, "224", bad)
            with self.assertRaises(ValueError, msg=bad):
                reducer.pays((4.5, 0.01), bad)
            with self.assertRaises(SystemExit, msg=bad), contextlib.redirect_stderr(io.StringIO()):
                reducer.main(["--ff", "x", "--ss", "x", "--fs", "x", "--block", "3", "1", "1",
                              "--retry-s", str(bad)])

    def test_a_hundred_clean_pairs_do_not_pay_at_30_s(self):
        # The exact zero-event bound, 1 - 0.05^(1/100) = 2.951 %, is above 0.82 / 30 = 2.733 %.
        self.assertAlmostEqual(reducer.bound(cell(both=100)), 1 - 0.05 ** (1 / 100))
        self.assertIsNone(reducer.certify(every_series(b3=cell(both=100)), "224", EDGE)[0])
        self.assertIsNotNone(reducer.certify(every_series(b3=cell(both=110)), "224", EDGE)[0])

    def test_rounding_up_can_only_fail_a_bin(self):
        self.assertAlmostEqual(reducer.rounded_up(0.027201), 0.0273)
        self.assertAlmostEqual(reducer.rounded_up(0.0273), 0.0273)
        self.assertGreaterEqual(reducer.rounded_up(EDGE - 1e-6), EDGE)
        # 1 lost of 172 bounds at 2.7282 %, 2.73 % once rounded up: an edge between the two
        # fails the bin.
        share = reducer.bound(cell(both=171, full_only=1))
        edge = (share + reducer.rounded_up(share)) / 2
        cells = every_series(b3=cell(both=171, full_only=1))
        self.assertEqual(reducer.certify(cells, "224", edge), (None, "bin +3 fails"))

    def test_the_share_is_the_largest_bound_passed(self):
        cells = every_series(b3=cell(both=300), b6=cell(both=600))
        cells[("4", "224", "moderate", 3)] = cell(both=150)
        row, _ = reducer.certify(cells, "224", EDGE)
        self.assertEqual(row[1], reducer.rounded_up(reducer.bound(cell(both=150))))

    def test_bins_are_half_up_exactly(self):
        below, under = math.nextafter(1.5, 0), math.nextafter(-1.5, -math.inf)
        self.assertEqual(below, 1.4999999999999998)  # (x / 3 + 0.5) rounds this one into +3
        readings = (1.5, below, -1.5, under, 4.5, math.nextafter(4.5, 0), 20.0)
        self.assertEqual([reducer.reading_bin(r) for r in readings], [3, 0, 0, -3, 6, 3, 21])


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
        # Trial 1: ff lost frame 3 (so sent no frame 4); trial 2: ss lost frame 4. Neither is a
        # pair's arm for that frame, so both frames read decoded both ways where they pair.
        lost3 = dict(UNSENT4, f3_decoded="0", f3_chirp="")
        arms = self.arms(seeds=(1, 2), ff=[(1, lost3)],
                         ss=[(2, {"f4_decoded": "0", "f4_chirp": ""})])
        all_cells, counts = reducer.paired(arms)
        self.assertEqual(all_cells[("3", "224", "good", 3)], Counter(both=2))
        self.assertEqual(all_cells[("4", "224", "good", 6)], Counter(both=1))
        self.assertEqual(counts, {("3", "good"): Counter(pairs=2),
                                  ("4", "good"): Counter(pairs=1, unsent=1)})

    def test_a_frame_pairs_only_on_the_same_key_down_and_readings(self):
        arms = self.arms(seeds=range(1, 7), fs=[(1, {"f4_decoded": "0", "f4_chirp": ""}),
                                                (2, {"f4_keyed_at": "401"}),
                                                (3, {"f4_chirp_reading": "6.5"}),
                                                (4, {"f4_reading": "6.5"}),
                                                (5, {"f3_chirp_reading": "3.75"}),
                                                (6, {"f3_reading": "3.75"})])
        all_cells, counts = reducer.paired(arms)
        self.assertEqual(counts["4", "good"], Counter(pairs=3, unaligned=3))
        self.assertEqual(all_cells[("4", "224", "good", 6)], Counter(full_only=1, both=2))
        self.assertEqual(counts["3", "good"], Counter(pairs=4, unaligned=2))

    def test_a_row_the_study_cannot_write_voids_the_input(self):
        bad = ({"forced_f3_chirp": "short"}, {"f4_chirp": "F"}, {"f4_decoded": "2"},
               {"f4_decoded": "2", "f4_chirp": ""}, {"f4_named": "225"}, {"f4_named": ""},
               dict(UNSENT4, f4_reading="6.25"), dict(UNSENT4, f4_named="224"),
               {"f3_decoded": "0", "f3_chirp": ""},
               {"f4_sent": "225"}, {"f3_chirp_reading": "nan"}, {"f4_keyed_at": "0"},
               {"f3_keyed_at": ""}, {"f4_decoded": "0"}, {"channel": "awgn"},
               {"f4_sent": "", "f4_decoded": "", "f4_chirp": ""})
        for fields in bad:
            with self.assertRaises(ValueError, msg=fields):
                reducer.load(self.write("fs.csv", [outcome("fs", 1, **fields)]), "fs")
        self.assertTrue(reducer.load(self.write("fs.csv", [outcome("fs", 1, **UNSENT4)]), "fs"))

    def test_a_short_or_long_row_voids_the_input(self):
        path = self.write("ff.csv", [outcome("ff", 1)])[0]
        lines = path.read_text(encoding="utf-8").splitlines()
        for row in (lines[1] + ",x", lines[1].rsplit(",", 1)[0]):
            path.write_text(lines[0] + "\n" + row + "\n", encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "column count"):
                reducer.load([path], "ff")

    def test_a_trial_counts_once_whatever_its_label_or_spelling(self):
        for fields in ({}, {"snr_db": "6"}, {"cell": "y"}, {"seed": "01"}):
            again = outcome("ff", 1)
            again.update(fields)
            with self.assertRaisesRegex(ValueError, "repeated call or trial"):
                reducer.load(self.write("ff.csv", [outcome("ff", 1), again]), "ff")

    def test_every_arm_holds_exactly_the_registered_calls_at_one_setting(self):
        registered = reducer.manifest([("3", "1", "2")], ("good",))
        self.assertEqual(registered, {("good", 3.0, 1, 0), ("good", 3.0, 2, 0)})
        reducer.matched(self.arms(seeds=(1, 2)), registered)
        with self.assertRaisesRegex(ValueError, "1 registered ones missing"):
            reducer.matched(self.arms(seeds=(1,)), registered)  # one shard gone from every arm
        with self.assertRaisesRegex(ValueError, "1 trials not registered"):
            reducer.matched(self.arms(seeds=(1, 2, 3)), registered)
        radio = reducer.matched(self.arms(seeds=(1, 2)), registered)
        self.assertEqual(radio["clock_ppm"], "0")
        with self.assertRaisesRegex(ValueError, "radio settings differ"):
            reducer.matched(self.arms(seeds=(1, 2), fs=[(1, {"clock_ppm": "50"})]), registered)
        # Codex: a whole trial at another clock in every arm, each arm agreeing with itself.
        other = {"clock_ppm": "50"}
        with self.assertRaisesRegex(ValueError, "radio settings differ"):
            reducer.matched(self.arms(seeds=(1, 2), ff=[(2, other)], ss=[(2, other)],
                                      fs=[(2, other)]), registered)


if __name__ == "__main__":
    unittest.main()
