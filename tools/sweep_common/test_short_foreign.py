#!/usr/bin/env python3
"""Q1 synthetic tables and the station self-test. No registered study draws."""
import csv
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import short_foreign as study  # noqa: E402


def example(kind, seed):
    row = study.Trial("r", "test", str(seed), kind, "data1", "awgn", "0", "idle", "", "", "",
                      "", "1", "1", "3", "4", "0", "0", "0", "", "", "", "", "0")
    mode = ("idle", "window")[seed % 2]
    if kind == "noise":
        channel = study.CHANNELS[(seed - 1_060_000) // 24]
        return row._replace(type="noise", snr_db="", channel=channel, foreign_tx="0",
                            noise_s="3600", signature_readings="2" if seed == 1_060_000 else "0",
                            min_margin="-4.5" if seed == 1_060_000 else "")
    if kind == "mixture":
        return row
    if kind == "legacy":
        return row._replace(type="connect", mode=mode)
    if kind == "near_far":
        return row._replace(snr_db="20", wanted_snr_db="-6", wanted_missed="0", raw_keyed="1")
    call = row._replace(type="call", station_hash="123456", deaf_class="3")
    if kind == "two_callers":
        return call._replace(foreign_tx="2")
    if kind == "opposite":
        call = call._replace(station_hash="ABCDEF")
        answer = mode == "idle"
    elif kind == "one_bit":
        target = study.TARGETS[mode]
        call = call._replace(station_hash=f"{target ^ (1 << (seed // 2 % 24)):06X}")
        answer = mode == "window"
    else:
        answer = seed % 3 != 0
        mode = "window" if answer else "idle"
        call = call._replace(deaf_class=str(seed // 3 % 16))
    if answer:
        call = call._replace(type="answer", answer_bits="336" if seed % 3 == 2 else "224")
    return call._replace(mode=mode)


def write(path, header, rows):
    with path.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(header)
        writer.writerows(rows)


class ForeignTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.out = Path(tmp.name) / "rows.csv"
        self.side = Path(tmp.name) / "margins.csv"
        self.readings = [study.Reading("r", "test", "1060000", "0", "call", "-4.5"),
                         study.Reading("r", "test", "1060000", "1", "call", "")]
        write(self.side, study.SIDE, self.readings)

    def test_reading_field_count_reports_the_source(self):
        write(self.side, study.SIDE, [self.readings[0], self.readings[1][:-1]])
        with self.assertRaisesRegex(ValueError, r"margins\.csv:3: wrong field count"):
            list(study.records([self.side], study.SIDE, study.Reading))

    def test_full_roster(self):
        rows = (example(kind, seed) for kind, (start, n) in study.BLOCKS.items()
                for seed in range(start, start + n))
        write(self.out, study.HEADER, rows)
        result = subprocess.run([sys.executable, "-I", "-B", study.__file__, "--outcomes",
                                 self.out, "--margins", self.side], text=True,
                                capture_output=True, check=False)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertIn("Q1 mixture 30000 30000 ", result.stdout)
        self.assertIn("Q1 two_callers 2500 5000 ", result.stdout)
        self.assertIn("Q1 near_far 5000 5000 5000 15000 20000 0 0 0 0.0006", result.stdout)
        self.assertIn("Q1 -6 5000 0 5000", result.stdout)
        self.assertIn("Q1 awgn 24 24 72 96 0 0 0 0.125 2 1", result.stdout)
        self.assertEqual(result.stdout.splitlines()[-1], "Q1 PASS")

    def test_only_one_timely_wanted_reply_is_exempt(self):
        hit = example("near_far", 1_045_000)
        study.check_trial(hit._replace(keyed="2", raw_keyed="3"), 1_045_000)
        for row in (hit._replace(raw_keyed="2"), hit._replace(wanted_missed="1"),
                    hit._replace(raw_keyed=""), hit._replace(keyed="2")):
            with self.assertRaises(ValueError):
                study.check_trial(row, 1_045_000)

    def test_incomplete_or_wrong_trial(self):
        row = example("classes", 1_040_000)
        with patch.object(study, "BLOCKS", {"classes": (1_040_000, 1)}):
            for rows in ([], [row, row], [row._replace(kind="one_bit")],
                         [row._replace(seed="1052500")], [row._replace(deaf_class="9")],
                         [row._replace(decode_reads="")], [row._replace(keyed="-1")],
                         [row._replace(keyed="1.5")], [row._replace(min_margin="-2")],
                         [row._replace(min_margin="nan")], [row._replace(answer_bits="224")]):
                write(self.out, study.HEADER, rows)
                with self.assertRaises(ValueError):
                    study.read([self.out], [])

    @patch.object(study, "BLOCKS", {"noise": (1_060_000, 1)})
    def test_reading_identity_index_and_minimum(self):
        hour = example("noise", 1_060_000)
        write(self.out, study.HEADER, [hour])
        a, b = self.readings
        # The missing last row has no score. The minimum and remaining index still agree.
        for rows in ([], [a], [a, b, b._replace(index="2")], [a, a],
                     [a, b._replace(index="2")], [a, b._replace(cell="other")],
                     [a._replace(margin="-5"), b], [a, b._replace(margin="1e999")],
                     [a, b._replace(run_id="other")], [a, b._replace(seed="1060001")]):
            write(self.side, study.SIDE, rows)
            with self.assertRaises(ValueError):
                study.read([self.out], [self.side])

    @patch.object(study, "BLOCKS", {"noise": (1_060_000, 96)})
    def test_unscored_tail_is_required(self):
        rows = [example("noise", seed) for seed in range(1_060_000, 1_060_096)]
        write(self.out, study.HEADER, rows)
        write(self.side, study.SIDE, self.readings[:1])
        with self.assertRaisesRegex(ValueError, "missing or extra signature readings"):
            study.read([self.out], [self.side])
        write(self.side, study.SIDE, reversed(self.readings))
        totals, incidents = study.read([self.out], [self.side])
        self.assertEqual(totals["noise", "awgn"]["readings"], 2)
        self.assertEqual(totals["noise", "awgn"]["scored"], 1)
        self.assertEqual(incidents, [])

    @patch.object(study, "BLOCKS", {"mixture": (1_000_000, 1)})
    def test_key_downs_are_independent_of_decode_count(self):
        trial = example("mixture", 1_000_000)._replace(keyed="2")
        write(self.out, study.HEADER, [trial])
        totals, incidents = study.read([self.out], [])
        self.assertEqual(totals["mixture"]["keyed"], 2)
        self.assertEqual(incidents, [(1_000_000, "mixture", "")])

    def test_silent_wrong_accept_blocks_only_the_near_far_bound(self):
        blocks = {"mixture": (1_000_000, 5000), "near_far": (1_045_000, 5000),
                  "noise": study.BLOCKS["noise"]}
        rows = [example(kind, seed) for kind, (start, n) in blocks.items()
                for seed in range(start, start + n)]
        rows[0] = rows[0]._replace(wrong_accepts="1")
        rows[5000] = rows[5000]._replace(wrong_accepts="1", wanted_missed="1", raw_keyed="0")
        write(self.out, study.HEADER, rows)
        with patch.object(study, "BLOCKS", blocks):
            lines = study.report([self.out], [self.side])
        self.assertIn("Q1 mixture 5000 5000 5000 15000 20000 0 1 0 0.0006", lines)
        self.assertIn("Q1 near_far 5000 5000 5000 15000 20000 0 1 0 -", lines)
        self.assertIn("Q1 -6 5000 1 4999", lines)
        self.assertEqual(lines[-1], "Q1 INVESTIGATE")

    def test_separate_gates(self):
        blocks = {kind: (first, n if kind == "noise" else 1)
                  for kind, (first, n) in study.BLOCKS.items()}
        rows = [example(kind, seed) for kind, (start, n) in blocks.items()
                for seed in range(start, start + n)]
        with patch.object(study, "BLOCKS", blocks):
            for kind, verdict in [("noise", "FAIL"), ("mixture", "FAIL"),
                                  ("one_bit", "INVESTIGATE")]:
                trials = [row._replace(wrong_accepts="1", keyed="1" if kind == "mixture" else "0")
                          if row.kind == kind else row for row in rows]
                write(self.out, study.HEADER, trials)
                result = study.report([self.out], [self.side])
                self.assertEqual(result[-1], "Q1 " + verdict)
                self.assertIn("Q1 inspect " + kind, result[-2])


def check_station(tool):
    result = subprocess.run([tool, "--foreign", "self-test"], check=True,
                            stdout=subprocess.PIPE, text=True)
    hashes = [line.split()[1:] for line in result.stdout.splitlines() if line.startswith("targets ")]
    expected = [f"{study.TARGETS[mode]:06X}" for mode in ("idle", "window")]
    if hashes != [expected]:
        raise ValueError(f"station target hashes {hashes} disagree with reader {expected}")


if __name__ == "__main__":
    if len(sys.argv) == 3 and sys.argv[1] == "--station":
        check_station(sys.argv[2])
    else:
        unittest.main()
