"""Synthetic receiver A/Bs with matched calls and known ratios of totals."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(__file__).with_name("compare_receivers.py")


def write(path, records):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0].keys())
        writer.writeheader()
        writer.writerows(records)


def read(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def fixture(root, candidate=False):
    # Four easy calls and four hard ones. The second receiver delivers all
    # eight yet uses enough extra airtime to lower its pooled rate.
    root.mkdir()
    calls = []
    for seed in range(1001, 1009):
        hard = seed >= 1005
        seconds = (5 if hard else 3) if candidate else (2 if hard else 1)
        delivered = 0 if hard and not candidate else 16
        calls.append(dict(cell=0, seed=seed, snr_db=8, elapsed_s=seconds, sent_rungs="4=1",
                          delivered_bytes=delivered, covered_bytes=16, acknowledged_bytes=delivered,
                          file_verdict="exact" if delivered else "corrupt"))
        trace = ("sample,station,event,turn,rx_burst,slots,rung,file_begin,file_end,ack_rung\n"
                 "100,A,data_sent,1,,1,4,,,\n100,A,member,1,,,,,,\n"
                 "200,B,decoded,,,,,,,\n200,B,covered,,,,,0,16,\n")
        if delivered:
            trace += ("200,B,file_received,,,,,,,\n300,B,ack_sent,1,,,,,,0\n"
                      "400,A,ack_disposition,1,,,,,,\n400,A,acknowledged,1,,,,0,16,\n"
                      f"{seconds * 48000},A,file_sent,,,,,,,\n")
        else:
            trace += ("200,B,file_corrupt,,,,,,,\n400,A,ack_disposition,1,,,,,,\n"
                      f"{seconds * 48000},A,transfer_failed,,,,,,,\n")
        (root / f"0-{seed}.csv").write_text(trace, encoding="utf-8")
    write(root / "calls.csv", calls[::-1] if candidate else calls)
    write(root / "summary.csv", [dict(
        arm="hold", policy="no_receiver_commands", channel="poor", trace="call_trace",
        snr_db=8, initial_rung=4, file_bytes=16, geometry="wide", peak=0.5, clock_ppm=0,
        dial_hz=0, keying="ptt", timeout_samples=480000, occupied_hz=2765.625, raw_bps=1229,
        shannon_bps=8218, first_seed=1001, seeds=8, pooled_bps=32 if candidate else 512 / 12,
        failures=0 if candidate else 4, failed_s=0 if candidate else 8,
        corrupt_files=0 if candidate else 4)])


class Receivers(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.a, self.b, self.out = [Path(temp.name) / k for k in ("a", "b", "out")]
        fixture(self.a)
        fixture(self.b, candidate=True)

    def compare(self, error=None):
        result = subprocess.run([sys.executable, "-I", "-B", PROGRAM, self.a, self.b, self.out],
                                capture_output=True, text=True, timeout=15)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
            self.assertFalse(self.out.exists())

    def test_more_deliveries_but_lower_pooled_rate(self):
        self.compare()
        pairs = read(self.out / "pairs.csv")
        self.assertEqual([int(p["seed"]) for p in pairs], list(range(1001, 1009)))
        self.assertEqual(pairs[-1]["baseline_verdict"], "corrupt")
        self.assertEqual(pairs[-1]["candidate_verdict"], "exact")
        self.assertEqual(float(pairs[-1]["delta_elapsed_s"]), 3)
        summary, = read(self.out / "summary.csv")
        self.assertEqual(int(summary["baseline_corrupt_files"]), 4)
        self.assertEqual(int(summary["candidate_corrupt_files"]), 0)
        self.assertEqual(float(summary["baseline_failed_s"]), 8)
        self.assertAlmostEqual(float(summary["mean_delta_bps"]), 64 / 3 + 64 / 5 - 64)
        self.assertAlmostEqual(float(summary["pooled_delta_bps"]), 32 - 512 / 12)
        # Nearest ranks contain seven and one easy calls respectively. The
        # two denominators must use the same mixture within each draw.
        self.assertAlmostEqual(float(summary["pooled_low95"]), 1024 / 26 - 896 / 9)
        self.assertAlmostEqual(float(summary["pooled_high95"]), 1024 / 38 - 128 / 15)

    def test_only_hold_on_matched_settings_with_integrity_evidence(self):
        path = self.b / "summary.csv"
        original, = read(path)
        for fields, error in (({"arm": "commands"}, "wrong arm"),
                              ({"policy": "commands"}, "commands enabled"),
                              ({"initial_rung": 7}, "wrong starting rung"),
                              ({"dial_hz": 1}, "different dial_hz"),
                              ({"corrupt_files": 1}, "wrong corrupt file count")):
            with self.subTest(fields=fields):
                write(path, [{**original, **fields}])
                self.compare(error)
        del original["corrupt_files"]
        write(path, [original])
        self.compare("missing file integrity data")

    def test_validate_each_seed_and_each_receiver_trace(self):
        path = self.a / "calls.csv"
        records = read(path)
        write(path, records[:-1] + records[:1])
        self.compare("duplicate seed")
        write(path, records)
        log = self.b / "0-1005.csv"
        log.write_text(log.read_text().replace("file_sent", "transfer_failed"))
        self.compare("delivery disagrees with station verdicts")

    def test_short_cell_cannot_support_a_receiver_comparison(self):
        path = self.b / "summary.csv"
        row, = read(path)
        write(path, [dict(row, seeds=7)])
        calls = self.b / "calls.csv"
        write(calls, read(calls)[1:])
        self.compare("eight paired seeds")

    def test_cannot_pair_a_run_with_itself(self):
        self.b = self.a
        self.compare("two report directories")


if __name__ == "__main__":
    unittest.main()
