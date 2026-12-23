"""Exercise S5a plan coverage and cross-cell decisions using synthetic CSV only."""

from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import s5a_report as study  # noqa: E402
from paired_calls import Call  # noqa: E402
from test_paired_calls import read, write  # noqa: E402
from test_s5a import BASE, fixture  # noqa: E402


UP = study.Cell("awgn", 10, 3, 100, "none")
DOWN = study.Cell("awgn", 10, 4, 100, "none")


def prepare(root, arm, key, times=BASE):
    # Translate the synthetic per-cell fixture to the registered shape.
    folder = root / str(key.initial_rung)
    fixture(folder, arm, times, key.initial_rung)
    summary, = read(folder / "summary.csv")
    summary.update(channel=key.channel, first_seed=76101)
    write(folder / "summary.csv", [summary])
    calls = read(folder / "calls.csv")
    for row, seed in zip(sorted(calls, key=lambda r: int(r["seed"])), range(76101, 76106)):
        row["seed"] = seed
        row["sent_path"] = row["sent_rungs"].replace("=", "x")
    write(folder / "calls.csv", calls)
    return folder


def moves(path, histogram, first="3", arm="commands", rate=8):
    record = dict(sent_path=path, sent_rungs=histogram, first_sent_rung=first, arm=arm)
    return study.sender_moves(Call(rate, 100.0, "none", None, record))


class SenderPath(unittest.TestCase):
    def test_missed_reply_can_return_to_the_robust_rung_after_probation_starts(self):
        self.assertEqual(moves("2x2 command 6x2 local 2x1", "2=3 6=2", "2"),
                         dict(command_up=1, command_down=0, local_down=1))
        # A refused re-cut can keep more than two bursts at the probationary rung.
        self.assertEqual(moves("3x1 command 5x3 local 3x2", "3=3 5=3")["local_down"], 1)
        # One turn is too few, unless the receiver commanded the return.
        with self.assertRaisesRegex(ValueError, "after one turn"):
            moves("3x2 command 4x1 local 3x1", "3=3 4=1")
        self.assertEqual(moves("3x2 command 4x1 command 3x1", "3=3 4=1")["command_down"], 1)

    def test_a_walk_down_crosses_to_rung_3(self):
        for path, hist, first in (
                ("13x2 local 12x2 local 3x1", "3=1 12=2 13=2", "13"),
                ("8x1 command 10x1 command 9x2 local 3x1", "3=1 8=1 9=2 10=1", "8")):
            with self.subTest(path=path):
                self.assertEqual(moves(path, hist, first),
                                 dict(command_up=0, command_down=0, local_down=1))
        for path, hist, first in (
                # Neither a step of its own before it nor two changes.
                ("13x2 local 3x1", "3=1 13=2", "13"),
                ("8x1 command 10x2 local 3x1", "3=1 8=1 10=2", "8"),
                # One turn at the rung it left.
                ("13x2 local 12x1 local 3x1", "3=1 12=1 13=2", "13"),
                # Rung 3 is the only one it crosses to.
                ("13x2 local 12x2 local 10x1", "10=1 12=2 13=2", "13"),
                ("13x2 local 12x2 local 2x1", "2=1 12=2 13=2", "13")):
            with self.subTest(path=path), self.assertRaisesRegex(ValueError, "local (drop|cross)"):
                moves(path, hist, first)

    def test_no_data_is_possible_only_on_failure_without_a_first_turn(self):
        self.assertEqual(moves("", "", "", rate=0),
                         dict(command_up=0, command_down=0, local_down=0))
        for first, histogram, rate in (("", "", 8), ("3", "", 0), ("", "3=1", 0)):
            with self.subTest(first=first, histogram=histogram), self.assertRaises(ValueError):
                moves("", histogram, first, rate=rate)

    def test_the_histogram_cannot_establish_a_start_or_the_number_of_revisits(self):
        for path, hist in (("4x1 command 3x1", "3=1 4=1"), ("3x1", ""),
                           ("3x1 command 4x1 local 3x1", "3=1 4=1"),
                           ("3x2 command 2x1", "3=2 4=1")):
            with self.subTest(path=path), self.assertRaises(ValueError):
                moves(path, hist)

    def test_rejects_unexplained_moves(self):
        for path, hist in (("3x1 command 3x1", "3=2"), ("3x1 unknown 4x1", "3=1 4=1"),
                           ("3x1 local 4x1", "3=1 4=1"), ("3x1 local 1x1", "3=1 1=1"),
                           ("3x1 command 5x1 local 2x1", "3=1 5=1 2=1"),
                           ("3x1 command 6x1 command 5x1 local 3x1", "3=2 5=1 6=1")):
            with self.subTest(path=path), self.assertRaises(ValueError):
                moves(path, hist)
        with self.assertRaisesRegex(ValueError, "source"):
            moves("3x1 command 2x1", "3=1 2=1", arm="hold")

    def test_exact_run_grammar_and_bounded_counts(self):
        for path in ("3x0", "3x01", "03x1", "3x+1", "3X1", "3x1 ", " 3x1", "3x1 command",
                     "3x1  local 2x1", "3x1\tcommand\t2x1", "3x1 command 14x1"):
            with self.subTest(path=path), self.assertRaises(ValueError):
                moves(path, "3=1")
        with self.assertRaisesRegex(ValueError, "oversized"):
            moves("3x" + "9" * 100000, "3=1")
        with self.assertRaisesRegex(ValueError, "invalid DATA run"):
            moves("3x3000000 command 4x3000000", "3=3000000 4=3000000")


class Coverage(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.extra = self.root / "crossings.csv"
        write(self.extra, [k._asdict() for k in (UP, DOWN)])

    def test_registered_sets(self):
        cells = set(study.base_plan())
        self.assertEqual(len(cells), 48)
        self.assertEqual(sum(len(k.seeds()) for k in cells), 795)
        self.assertEqual(study.plan(self.extra), cells | {UP, DOWN})
        fades = [k for k in cells if k.level.startswith("slow-fade ")]
        self.assertEqual(len(fades), 5)
        for key in fades:
            self.assertEqual(len(key.seeds()), 20)
            self.assertIn(key._replace(level="none"), cells)
        self.assertIn(study.Cell("moderate", 20, 4, 65536, "0:0 60:0 70:-20 190:-20 200:0"), cells)
        self.assertEqual(len([k for k in cells if k.file_bytes == 1024]), 8)
        self.assertEqual(len([k for k in cells if k.initial_rung == 13]), 12)

    def test_bad_supplements(self):
        for keys in ([UP], [DOWN], [UP, DOWN, UP], [UP, DOWN, next(study.base_plan())],
                     [UP, DOWN._replace(initial_rung=14)], [DOWN, UP._replace(channel="missing")],
                     [UP, DOWN._replace(snr_db=float("nan"))]):
            with self.subTest(keys=keys), self.assertRaises(ValueError):
                write(self.extra, [k._asdict() for k in keys])
                study.plan(self.extra)

    def test_report_reads_both_arms_and_requires_a_fresh_output(self):
        arms = self.root / "hold", self.root / "commands"
        for path in arms:
            path.mkdir()
            for k in (UP, DOWN):
                prepare(path, path.name, k)
        path = arms[1] / "3" / "calls.csv"
        calls = read(path)
        calls[0].update(sent_rungs="3=4 4=2 5=1",
                        sent_path="3x2 command 4x2 local 3x1 command 5x1 command 3x1")
        calls[1].update(sent_rungs="3=1 2=1", sent_path="3x1 command 2x1")
        write(path, calls)
        path = arms[0] / "4" / "calls.csv"
        calls = read(path)
        calls[0].update(sent_rungs="3=1 4=2", sent_path="4x2 local 3x1")
        write(path, calls)
        target = self.root / "report.csv"
        with self.assertRaisesRegex(ValueError, "missing hold"):
            study.report(self.extra, *arms, target)
        self.assertFalse(target.exists())
        with patch.object(study, "base_plan", return_value=()):
            study.report(self.extra, *arms, target)
        result = read(target)
        self.assertEqual([r["initial_rung"] for r in result], ["3", "4"])
        self.assertEqual([r["commands_both_families"] for r in result], ["1", "0"])
        self.assertEqual([r["hold_both_families"] for r in result], ["0", "1"])
        for arm, row, expected in (("commands", result[0], ["2", "1", "1", "1"]),
                                   ("hold", result[1], ["0", "0", "1", "0"])):
            fields = ("command_up", "command_down", "local_down", "both_directions")
            self.assertEqual([row[arm + "_" + field] for field in fields], expected)
        self.assertTrue(all(r["verdict"] == "no_regression" and r["worst_delta"] == "True"
                            and r["h_investigation"] == "False" for r in result))
        with self.assertRaisesRegex(ValueError, "already exists"):
            study.report(self.extra, *arms, target)
        self.assertEqual(read(target), result)

    def test_fixed_start_report_requires_the_path_column_even_for_failed_dials(self):
        arms = self.root / "hold", self.root / "commands"
        for path in arms:
            path.mkdir()
            for key in (UP, DOWN):
                prepare(path, path.name, key, [-30] * 5)
        path = arms[0] / "3" / "calls.csv"
        calls = read(path)
        for call in calls:
            del call["sent_path"]
        write(path, calls)
        target = self.root / "report.csv"
        with patch.object(study, "base_plan", return_value=()):
            with self.assertRaisesRegex(ValueError, "missing sent_path"):
                study.report(self.extra, *arms, target)
            self.assertFalse(target.exists())
            write(path, [dict(call, sent_path="") for call in calls])
            study.report(self.extra, *arms, target)
        for row in read(target):
            self.assertEqual(row["verdict"], "floor")
            self.assertEqual((row["hold_both_families"], row["commands_both_families"]), ("0", "0"))

    def test_extra_and_duplicate_sweeps(self):
        root = self.root / "hold"
        root.mkdir()
        folder = prepare(root, "hold", UP)
        with self.assertRaisesRegex(ValueError, "unregistered"):
            study.collect(root, "hold", {DOWN})
        copy = shutil.copytree(folder, root / "again")
        with self.assertRaisesRegex(ValueError, "duplicate"):
            study.collect(root, "hold", {UP})
        (copy / "orphan.csv").touch()
        with self.assertRaisesRegex(ValueError, "two sweep tables"):
            study.collect(root, "hold", {UP})

    def test_matched_but_off_plan(self):
        root = self.root / "hold"
        root.mkdir()
        folder = prepare(root, "hold", UP)
        original, = read(folder / "summary.csv")
        for field, value in (("dial_hz", "7.3"), ("ofdm_window", "8"), ("caller_short", "1"),
                             ("keying", "vox"), ("timeout_samples", "48000"),
                             ("channel", "good"), ("occupied_hz", "492.1875")):
            with self.subTest(field=field), self.assertRaises(ValueError):
                write(folder / "summary.csv", [dict(original, **{field: value})])
                study.collect(root, "hold", {UP})

    def test_fade_is_compared_with_the_right_stationary_case(self):
        slow = DOWN._replace(level="slow-fade 3:60")
        for verdict, flag in (("no_regression", True), ("floor", False),
                              ("unresolved", False), ("lost_delivery", False)):
            rows = {UP: dict(verdict="no_regression", mean_delta_bps=2.0),
                    DOWN: dict(verdict=verdict, mean_delta_bps=0.0),
                    slow: dict(verdict="unresolved", mean_delta_bps=-1.0)}
            study.annotate(rows)
            self.assertEqual(rows[slow]["h_investigation"], flag)
            self.assertTrue(rows[slow]["worst_delta"])
            self.assertFalse(rows[DOWN]["h_investigation"])
        rows = {DOWN: dict(verdict="floor", mean_delta_bps=0.0)}
        study.annotate(rows)
        self.assertFalse(rows[DOWN]["worst_delta"])


if __name__ == "__main__":
    unittest.main()
