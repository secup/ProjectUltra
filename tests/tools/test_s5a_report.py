"""Exercise S5a plan coverage and cross-cell decisions using synthetic CSV only."""

from pathlib import Path
import shutil
import sys
from tempfile import TemporaryDirectory
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import s5a_report as study  # noqa: E402
from test_paired_calls import read, write  # noqa: E402
from test_s5a import BASE, fixture  # noqa: E402


UP = study.Cell("awgn", 10, 3, 100, "none")
DOWN = study.Cell("awgn", 10, 4, 100, "none")


def prepare(root, arm, key):
    # Translate the synthetic per-cell fixture to the registered shape.
    folder = root / str(key.initial_rung)
    fixture(folder, arm, BASE, key.initial_rung)
    summary, = read(folder / "summary.csv")
    summary.update(channel=key.channel, first_seed=76101)
    write(folder / "summary.csv", [summary])
    calls = read(folder / "calls.csv")
    for row, seed in zip(sorted(calls, key=lambda r: int(r["seed"])), range(76101, 76106)):
        row["seed"] = seed
    write(folder / "calls.csv", calls)
    return folder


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
        calls[0]["sent_rungs"] = "4=3 3=2"
        calls[1]["sent_rungs"] = "3=1 2=1"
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
        self.assertEqual([r["hold_both_families"] for r in result], ["0", "0"])
        self.assertTrue(all(r["verdict"] == "no_regression" and r["worst_delta"] == "True"
                            and r["h_investigation"] == "False" for r in result))
        with self.assertRaisesRegex(ValueError, "already exists"):
            study.report(self.extra, *arms, target)
        self.assertEqual(read(target), result)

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
