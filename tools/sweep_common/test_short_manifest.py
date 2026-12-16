#!/usr/bin/env python3
"""The study reader must see every planned seed, including failures before the cutoff."""
import io
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_call as study  # noqa: E402
from short_fixtures import CASES, write_rows  # noqa: E402

HEADER = "file_bytes,cell,start,count,arms,calls\n"
PLAN = ("256,awgn_0,3,3,00+11,1\n256,twocalls_awgn_0,6,1,00+11,2\n"
        "4096,awgn_0,7,1,00+11,1\n256,topup_awgn_0,8,1,11,1\n")


class ManifestTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.rows = study.read([CASES])

    def run_plan(self, rows, plan):
        with tempfile.TemporaryDirectory() as work:
            out = Path(work) / "trials.csv"
            write_rows(out, rows)
            args = [sys.executable, "-I", "-B", study.__file__, "--state", "12"]
            if plan is not None:
                path = Path(work) / "plan.csv"
                path.write_text(HEADER + plan, encoding="utf-8")
                args.extend(["--manifest", str(path)])
            return subprocess.run([*args, str(out)], text=True, capture_output=True)

    def test_plan_is_mandatory(self):
        result = self.run_plan(self.rows, None)
        self.assertEqual(result.returncode, 2)
        self.assertFalse(result.stdout)

    def test_missing_whole_failure_before_the_cutoff(self):
        a, b = [r for r in self.rows if r.seed == 7]
        trials = []
        for seed in range(100, 201):
            trials.extend((a._replace(seed=seed),
                           b._replace(seed=seed, burst1_decoded=int(seed >= 109))))
        plan = "4096,awgn_0,100,101,00+11,1\n"
        result = self.run_plan(trials, plan)
        self.assertEqual(result.returncode, 1)
        self.assertIn("validation stream", result.stderr)
        self.assertFalse(result.stdout)
        # Score the cutoff separately. These synthetic seeds must never pass the CLI.
        self.assertEqual(study.coverage([r.burst1_decoded for r in trials[1::2]], 100, 0.85).result,
                         study.FAIL)
        self.assertEqual(study.coverage([r.burst1_decoded for r in trials[3::2]], 100, 0.85).result,
                         study.PASS)
        # Removing the first failed pair would promote a later success to 92/100.
        result = self.run_plan(trials[2:], plan)
        self.assertEqual(result.returncode, 1)
        self.assertIn("manifest line 2: missing awgn_0 seed 100", result.stderr)
        self.assertFalse(result.stdout)

    def test_full_only_topup_is_always_invalid(self):
        full = next(r for r in self.rows if r.seed == 3 and study.arm(r) == study.manifest.FULL)
        orphan = full._replace(cell="topup_awgn_0", seed=9)
        for extra in ("", "256,topup_awgn_0,9,1,00,1\n"):
            result = self.run_plan([*self.rows, orphan], PLAN + extra)
            self.assertEqual(result.returncode, 1)
            self.assertIn("topup_awgn_0", result.stderr)
            self.assertFalse(result.stdout)

    def test_every_arm_call_and_extra(self):
        check = study.manifest.check
        check(io.StringIO(HEADER + PLAN), self.rows[::-1])
        for i in range(len(self.rows)):
            with self.assertRaisesRegex(ValueError, "missing"):
                check(io.StringIO(HEADER + PLAN), self.rows[:i] + self.rows[i + 1:])
        with self.assertRaisesRegex(ValueError, "unplanned"):
            check(io.StringIO(HEADER + PLAN), [*self.rows, self.rows[0]._replace(seed=90)])
        with self.assertRaisesRegex(ValueError, "duplicate"):
            check(io.StringIO(HEADER + PLAN), [*self.rows, self.rows[0]])

    def test_bad_plan(self):
        for bad in ("", "bad", HEADER, HEADER + PLAN.replace("3,3", "3,0"),
                    HEADER + PLAN.replace("3,3", "3,18446744073709551614"),
                    HEADER + PLAN.replace("00+11,2", "00+11,1"),
                    HEADER + PLAN.replace("11,1", "00,1"),
                    HEADER + PLAN + "256,awgn_0,4,1,00+11,1\n"):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                study.manifest.check(io.StringIO(bad), self.rows)

    def test_mixed_only_for_messages_and_bootstrap_order(self):
        for flags in ("10", "01"):
            cell = f"mixed{flags}_awgn_0"
            with self.assertRaises(ValueError):
                study.manifest.layout(4096, cell)
            self.assertEqual(study.manifest.layout(256, cell)[0][1], tuple(map(int, flags)))
        self.assertEqual(list(study.GRID)[10:18], [
            "vox_awgn_0", "vox_good_0", "dial_awgn_0", "dial_good_0",
            "mixed10_awgn_0", "mixed01_awgn_0", "crossed_awgn_0", "crossed_good_0"])


if __name__ == "__main__":
    unittest.main()
