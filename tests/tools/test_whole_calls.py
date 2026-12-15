"""End-to-end checks for whole-call reports using the production sweep executable."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(sys.argv.pop(1)).resolve()


class WholeCalls(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)

    def run_arm(self, folder, status=0, **overrides):
        options = {"arm": "hold", "rung": "4", "snr-db": "-12,3", "jobs": "2",
                   "timeout-s": "0.02", "out": str(self.root / folder)}
        options.update(overrides)
        args = [str(PROGRAM)]
        for name, value in options.items():
            if value is not None:
                args += ["--" + name, value]
        result = subprocess.run(args, capture_output=True, text=True, timeout=30)
        self.assertEqual(result.returncode, status, result.stderr)
        return self.root / folder

    def test_rejects_an_unsupported_or_ambiguous_plan(self):
        for case in ({"geometry": "narrow"}, {"rung": "3"}, {"rung": None},
                     {"rung": "260"}, {"seeds": "4"}, {"seed": "1000"},
                     {"seed": "1397"}, {"seeds": str(2**64 - 1)}, {"arm": "auto"},
                     {"arm": None}, {"snr-db": "3,3"}, {"out": None}):
            with self.subTest(case=case):
                self.assertFalse(self.run_arm("bad", 2, **case).exists())

    def test_failed_calls_cost_airtime_and_leave_identical_logs(self):
        # Timeout before the first handshake. Exercise both arms and job counts
        # without spending an entire transfer in every CI job.
        left = self.run_arm("a", 3, require="1", jobs="1")
        right = self.run_arm("b", arm="commands")
        names = {f"{row}-{seed}.csv" for row in (0, 1) for seed in range(1001, 1006)}
        for root in (left, right):
            self.assertEqual({path.name for path in root.iterdir()},
                             names | {"summary.csv", "calls.csv"})
        for name in names | {"calls.csv"}:
            self.assertEqual((left / name).read_bytes(), (right / name).read_bytes())
        checker = Path(__file__).with_name("check_call_pair.py")
        subprocess.run([sys.executable, "-I", "-B", checker, left, right],
                       check=True, timeout=10)
        with (left / "calls.csv").open(newline="") as stream:
            calls = list(csv.DictReader(stream))
        self.assertEqual(len(calls), 10)
        for call in calls:
            self.assertEqual(call["connect_s"], "")
            self.assertEqual(float(call["elapsed_s"]), 0.02)
            self.assertEqual(int(call["delivered_bytes"]), 0)
        with (left / "summary.csv").open(newline="") as stream:
            cells = list(csv.DictReader(stream))
        self.assertEqual(len(cells), 2)
        self.assertEqual(sum(int(cell["worst"]) for cell in cells), 1)
        for cell in cells:
            self.assertEqual(int(cell["failures"]), 5)
            self.assertAlmostEqual(float(cell["failed_s"]), 0.1)
            self.assertEqual(float(cell["mean_bps"]), 0)
            self.assertEqual(float(cell["pooled_bps"]), 0)
            self.assertEqual(cell["policy"], "no_receiver_commands")
        previous = (left / "summary.csv").read_bytes()
        self.run_arm("a", 2, arm="commands")
        self.assertEqual((left / "summary.csv").read_bytes(), previous)

    def test_the_pair_check_rejects_idle_time_even_if_both_reports_agree(self):
        left = self.run_arm("a")
        right = self.run_arm("b", arm="commands")
        # Both ends finished before the 960-sample timeout. An answerer that
        # never accepted DATA has no separate transfer failure event.
        for folder in (left, right):
            (folder / "0-1001.csv").write_text(
                "sample,station,event,rung,epoch,file_begin,file_end\n"
                "100,B,connected,,,,\n200,B,disconnected,,,,\n600,A,transfer_failed,,,,\n",
                encoding="utf-8")
        checker = Path(__file__).with_name("check_call_pair.py")
        result = subprocess.run([sys.executable, "-I", "-B", checker, left, right],
                                capture_output=True, text=True, timeout=10)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("idle time", result.stderr)


if __name__ == "__main__":
    unittest.main()
