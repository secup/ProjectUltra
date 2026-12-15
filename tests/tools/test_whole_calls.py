"""End-to-end checks for whole-call reports using the production sweep executable."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(sys.argv.pop(1)).resolve()
CHECKER = Path(__file__).with_name("check_call_pair.py")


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
                     {"rung": "260"}, {"seeds": "4"}, {"seed": "54197"},
                     {"seed": "55400"}, {"seeds": str(2**64 - 1)}, {"arm": "auto"},
                     {"arm": None}, {"snr-db": "3,3"}, {"out": None}):
            with self.subTest(case=case):
                self.assertFalse(self.run_arm("bad", 2, **case).exists())

    def test_seed_allocation_is_recorded_outside_the_default_block(self):
        folder = self.run_arm("seeds", seed="1397", **{"snr-db": "3"})
        with (folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual((row["first_seed"], row["seeds"]), ("1397", "5"))
        self.assertTrue((folder / "0-1401.csv").is_file())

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
        self.check_pair(left, right)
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
            self.assertEqual(cell["geometry"], "wide")
            self.assertEqual(cell["keying"], "ptt")
            self.assertEqual(int(cell["timeout_samples"]), 960)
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
        self.check_pair(left, right, "idle time")

    def check_pair(self, left, right, error=None):
        result = subprocess.run([sys.executable, "-I", "-B", CHECKER, left, right],
                                capture_output=True, text=True, timeout=10)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)

    def test_identical_empty_logs_do_not_prove_matching_radios(self):
        left = self.run_arm("a")
        for key, value in (("dial-hz", "7.3"), ("clock-ppm", "100"), ("vox", "1")):
            with self.subTest(key=key):
                right = self.run_arm(key, arm="commands", **{key: value})
                self.assertEqual((left / "calls.csv").read_bytes(),
                                 (right / "calls.csv").read_bytes())
                self.check_pair(left, right, "different summaries")

    def test_compare_verdicts_on_the_air_clock(self):
        # Opposite 50 ppm card offsets. Both verdicts fall at air sample 20000.
        options = {"snr-db": "3", "clock-ppm": "100", "timeout-s": str(20000 / 48000)}
        left = self.run_arm("a", **options)
        right = self.run_arm("b", arm="commands", **options)
        for folder in (left, right):
            (folder / "0-1001.csv").write_text(
                "sample,station,event,rung,epoch,file_begin,file_end\n"
                "19999,A,transfer_failed,,,,\n20001,B,transfer_failed,,,,\n",
                encoding="utf-8")
        self.check_pair(left, right)

    def test_incomplete_call_must_charge_the_actual_timeout(self):
        left = self.run_arm("a")
        right = self.run_arm("b", arm="commands")
        for folder in (left, right):
            summary = folder / "summary.csv"
            lines = summary.read_text(encoding="utf-8").splitlines()
            with summary.open("w", newline="", encoding="utf-8") as out:
                rows = csv.DictReader(lines)
                writer = csv.DictWriter(out, fieldnames=rows.fieldnames)
                writer.writeheader()
                for row in rows:
                    row["timeout_samples"] = 961
                    writer.writerow(row)
        self.check_pair(left, right, "timeout")


if __name__ == "__main__":
    unittest.main()
