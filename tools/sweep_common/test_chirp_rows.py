#!/usr/bin/env python3
"""chirp_rows on constructed cells and outcomes (Codex on cut25)."""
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


def cell(both=0, full_only=0, short_only=0, neither=0):
    return Counter(both=both, full_only=full_only, short_only=short_only, neither=neither)


def outcome(arm, seed, keyed4="400", decoded4="1", heard4=None, reading3="4.5"):
    """One call's row of `arm`: frames 3 and 4 sent at 224, each decoded behind the arm's chirp."""
    f3, f4 = reducer.ARMS[arm]
    if heard4 is None:
        heard4 = reducer.HEARD[f4] if decoded4 == "1" else ""
    r = dict.fromkeys(study.HEADER + study.CHIRP_COLUMNS, "")
    r.update(cell="x", channel="good", snr_db="3", seed=str(seed), call="0",
             f3_sent="224", f3_decoded="1", f3_chirp_reading=reading3, f3_keyed_at="300",
             f3_chirp=reducer.HEARD[f3], f4_sent="224", f4_decoded=decoded4,
             f4_chirp_reading="6.25", f4_keyed_at=keyed4,
             f4_chirp=heard4,
             forced_f3_chirp=f3, forced_f4_chirp=f4)
    return r


class Rows(unittest.TestCase):
    def test_the_row_is_the_worst_cell_not_the_pool(self):
        small, large = cell(both=40), cell(both=159)
        table = reducer.rows({("3", "224", "good", 6): small, ("4", "224", "poor", 6): large})
        self.assertEqual(table["224"], [(7.5, reducer.bound(small))])
        self.assertGreater(reducer.bound(small), reducer.bound(cell(both=199)))
        self.assertGreater(reducer.bound(small), 0.0)

    def test_a_cell_under_forty_pairs_casts_no_vote(self):
        table = reducer.rows({("3", "336", "good", 3): cell(both=300),
                              ("4", "336", "moderate", 3): cell(both=20, full_only=19)})
        self.assertEqual(table["336"], [(4.5, reducer.bound(cell(both=300)))])

    def test_a_higher_bin_never_raises_the_share(self):
        low, thin, high = cell(both=200, full_only=2), cell(both=45), cell(both=600)
        self.assertGreater(reducer.bound(thin), reducer.bound(low))
        table = reducer.rows({("3", "224", "good", 3): low, ("3", "224", "good", 6): thin,
                              ("3", "224", "good", 9): high})
        self.assertEqual(table["224"], [(4.5, reducer.bound(low)), (10.5, reducer.bound(high))])

    def test_rounding_up_keeps_the_table_falling_and_finds_where_it_pays(self):
        table = reducer.rounded_up([(4.5, 0.0401), (7.5, 0.0405), (10.5, 0.0049)])
        self.assertEqual(table, [(4.5, 0.041), (10.5, 0.005)])
        start = reducer.pays_from(table, 30.0)
        self.assertAlmostEqual(start, 4.5 + 6 * (0.041 - 0.82 / 30) / (0.041 - 0.005))
        self.assertIsNone(reducer.pays_from([(4.5, 0.5)], 30.0))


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

    def test_frame_4_pairs_only_on_the_same_key_down(self):
        ff = reducer.load(self.write("ff.csv", [outcome("ff", 1), outcome("ff", 2)]), "ff")
        fs = reducer.load(self.write("fs.csv", [outcome("fs", 1, decoded4="0"),
                                                outcome("fs", 2, keyed4="401")]), "fs")
        counts = Counter()
        out = reducer.cells(ff, fs, "4", counts)
        self.assertEqual(counts, Counter(pairs=1, unaligned=1))
        self.assertEqual(out[("4", "224", "good", 6)], Counter(full_only=1))

    def test_frame_3_pairs_only_on_the_same_signature_reading(self):
        ff = reducer.load(self.write("ff.csv", [outcome("ff", 1)]), "ff")
        ss = reducer.load(self.write("ss.csv", [outcome("ss", 1, reading3="4.75")]), "ss")
        counts = Counter()
        self.assertFalse(reducer.cells(ff, ss, "3", counts))
        self.assertEqual(counts, Counter(unaligned=1))

    def test_another_arms_row_or_chirp_voids_the_input(self):
        with self.assertRaisesRegex(ValueError, "expected fs"):
            reducer.load(self.write("ff.csv", [outcome("ff", 1)]), "fs")
        with self.assertRaisesRegex(ValueError, "behind the other chirp"):
            reducer.load(self.write("fs.csv", [outcome("fs", 1, heard4="F")]), "fs")
        with self.assertRaisesRegex(ValueError, "repeated call"):
            reducer.load(self.write("ff.csv", [outcome("ff", 1), outcome("ff", 1)]), "ff")


if __name__ == "__main__":
    unittest.main()
