#!/usr/bin/env python3
"""The study's reader on outcomes transfer_sweep wrote (Codex on cut25): the tool's own header and
rows through short_call.read, the 40 columns of a file written before the chirp columns, a
frame 4 that never went, a malformed header and a forced arm's row.
Usage: test_short_call_written.py TRANSFER_SWEEP"""
import csv
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_call as study  # noqa: E402
import short_manifest as manifest  # noqa: E402
import short_plan as plan  # noqa: E402

TOOL = None
# One message call per arm on a clean cell: a short exchange through frame 4 and delivered.
BLOCK = plan.Block(manifest.MESSAGE, "awgn_10", 1_080_000, 1)


def write(path, header, rows):
    with open(path, "w", encoding="utf-8", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(header)
        writer.writerows(rows)


class WrittenOutcomes(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.temp = tempfile.TemporaryDirectory()
        cls.root = Path(cls.temp.name)
        cls.paths = []
        for arm in manifest.layout(BLOCK.file_bytes, BLOCK.cell)[0]:
            path = cls.root / f"{arm[0]}{arm[1]}.csv"
            subprocess.run([TOOL, *plan.command(BLOCK, arm, 1, path)], cwd=cls.root,
                           stdout=subprocess.DEVNULL, check=True)
            cls.paths.append(path)
        with open(cls.paths[-1], newline="", encoding="utf-8") as file:
            cls.header, *cls.rows = list(csv.reader(file))

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()

    def variant(self, name, header, rows):
        path = self.root / name
        write(path, header, rows)
        return path

    def test_the_tools_own_outcomes_read(self):
        self.assertEqual(self.header, study.HEADER + study.CHIRP_COLUMNS)
        rows = study.read(self.paths)
        self.assertEqual(len(rows), 2)
        short = [r for r in rows if manifest.arm(r) == manifest.SHORT]
        self.assertEqual(len(short), 1)
        self.assertTrue(short[0].short_done and short[0].f4_sent is not None)

    def test_the_legacy_columns_read_alike(self):
        columns = [r[:len(study.HEADER)] for r in self.rows]
        legacy = self.variant("legacy.csv", study.HEADER, columns)
        self.assertEqual(study.read([legacy]), study.read([self.paths[-1]]))

    def test_a_frame_4_that_never_went_reads(self):
        rows = [list(r) for r in self.rows]
        for r in rows:
            f4 = study.HEADER.index("f4_reading")
            r[f4:f4 + 4] = [""] * 4
            r[len(study.HEADER) + 5:] = [""] * 3
        r = study.read([self.variant("no_frame4.csv", self.header, rows)])[0]
        self.assertIsNone(r.f4_sent)
        self.assertIsNotNone(r.f3_sent)

    def test_a_malformed_header_is_refused(self):
        bad = self.variant("bad.csv", self.header[:-1], [r[:-1] for r in self.rows])
        with self.assertRaisesRegex(ValueError, "wrong header"):
            study.read([bad])

    def test_a_row_short_of_its_header_is_refused(self):
        bad = self.variant("short_row.csv", self.header, [r[:len(study.HEADER)] for r in self.rows])
        with self.assertRaisesRegex(ValueError, "wrong column count"):
            study.read([bad])

    def test_a_forced_arm_is_refused(self):
        rows = [list(r) for r in self.rows]
        rows[0][len(study.HEADER)] = "short"
        forced = self.variant("forced.csv", self.header, rows)
        with self.assertRaisesRegex(ValueError, "forced chirp"):
            study.read([forced])


if __name__ == "__main__":
    TOOL = os.path.abspath(sys.argv.pop(1))
    unittest.main()
