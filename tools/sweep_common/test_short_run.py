#!/usr/bin/env python3
"""Exercise the study runner using constructed observations and a fake transfer writer."""
import contextlib
import io
import json
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, os.fspath(HERE))
import short_run as runner  # noqa: E402
import short_call as study  # noqa: E402
import short_plan as plan  # noqa: E402
from test_short_call import fixture_plan, write_rows  # noqa: E402
from test_short_plan import results, walk  # noqa: E402


class RunnerTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = study.read([HERE / "short_call_cases.csv"])[0]

    def setUp(self):
        temp = tempfile.TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.root = Path(temp.name)

    def fake(self, argv, root, log):
        opts = dict(zip(argv[1::2], argv[2::2]))
        size, first, n = (int(opts[k]) for k in ("--file-bytes", "--seed", "--seeds"))
        cell = opts["--cell"]
        block = plan.Block(size, cell, first, n)
        with (root / "manifest.csv").open(encoding="utf-8") as file:
            self.assertIn(plan.roster([block]).splitlines()[1], file.read().splitlines())
        self.assertEqual(opts["--timeout-s"], "300")
        self.assertLessEqual(int(opts["--jobs"]), 4)
        arm = tuple(map(int, opts["--short-attempts"].split(",")))
        trials = results([block], self.base, lambda row: row)
        rows = [r._replace(f3_reading=0.6, f3_named=224, f3_sent=224, f3_decoded=1,
                           f4_reading=0.8, f4_named=224, f4_sent=224, f4_decoded=1)
                if arm == (1, 1) else r
                for r in trials if study.arm(r) == arm]
        write_rows(root / opts["--outcomes"], rows)

    def test_message_roster_before_execution(self):
        files = runner.drive("messages", "fake", 4, self.root, self.fake)
        self.assertEqual(len(files), 50)  # 24 paired cells, two short-only additions
        self.assertEqual(len(set(files)), len(files))
        with (self.root / "commands.jsonl").open(encoding="utf-8") as log:
            self.assertEqual([json.loads(line)[-1] for line in log], [p.name for p in files])
        with patch.object(study, "delivery", return_value=study.PASS) as score:
            report = runner.analyze("messages", self.root, files, 1_093_000)
            self.assertIn("Q3 PASS", report)
            self.assertIn("Q4 PASS", report)
            self.assertEqual(len(score.call_args.args[0]), 24)
        with self.assertRaisesRegex(ValueError, "missing"):
            runner.analyze("messages", self.root, files[2:], 1_093_000)
        with self.assertRaises(FileExistsError):
            runner.drive("messages", "fake", 4, self.root, self.fake)

    def test_wrong_topup_or_incomplete_grid_stops_before_scoring(self):
        files = runner.drive("messages", "fake", 4, self.root, self.fake)
        changed = [row._replace(cell="topup_moderate_10", snr_db=10)
                   if row.cell == "topup_moderate_0" else row for row in study.read(files)]
        for rows in (changed, changed[2:]):
            output = io.StringIO()
            with self.assertRaisesRegex(ValueError, "missing"), contextlib.redirect_stdout(output):
                study.analyze(rows, 1_093_000, fixture_plan(rows))
            self.assertFalse(output.getvalue())

    def test_failed_code_choice_stops_message_verdict(self):
        files = runner.drive("messages", "fake", 4, self.root, self.fake)
        with patch.object(study, "code_choice", return_value=study.FAIL), \
                patch.object(study, "delivery") as score:
            report = runner.analyze("messages", self.root, files, 1_093_000)
            self.assertEqual(report, "Q3 FAIL\n")
            score.assert_not_called()

    def test_replay_stops_on_failed_code_choice_after_refit(self):
        files = runner.drive("after_gap", "fake", 4, self.root, self.fake)
        first_short = self.root / "1084000-11.csv"
        trials = study.read([first_short])
        write_rows(first_short, [row._replace(f3_decoded=0) for row in trials])
        runner_report = runner.analyze("after_gap", self.root, files, 1_093_025)
        replay = study.report(files, 1_093_025, self.root / "manifest.csv")
        self.assertEqual(replay, runner_report)
        self.assertIn("Q3 FAIL", replay)
        self.assertNotIn("Q4", replay)

    def test_validation_size_and_fixed_bootstrap_states(self):
        for phase, size, seed, first in (("messages", 256, 1_080_000, 1_093_000),
                                          ("after_gap", 256, 1_085_999, 1_093_025),
                                          ("bursts", 4096, 1_086_000, 1_093_050),
                                          ("after_margin", 4096, 1_090_999, 1_093_054)):
            manifest = study.manifest
            self.assertEqual(manifest.validation_phase(seed, size), phase)
            with self.assertRaisesRegex(ValueError, "wrong file size"):
                manifest.validation_phase(seed, 4096 if size == 256 else 256)
            self.assertEqual(manifest.bootstrap_state(phase), first)
            for other in (first - 1, first + 1, 1_099_999):
                with self.assertRaisesRegex(ValueError, "bootstrap state"):
                    manifest.check_state(phase, other)

    def test_replay_cannot_pick_another_bootstrap_state(self):
        files = runner.drive("messages", "fake", 4, self.root, self.fake)
        with self.assertRaisesRegex(ValueError, "1093000"):
            study.report(files, 1_093_001, self.root / "manifest.csv")

    def test_failed_writer_stops_before_topup(self):
        def failed(argv, root, log):
            raise subprocess.CalledProcessError(4, argv)

        with self.assertRaises(subprocess.CalledProcessError):
            runner.drive("messages", "fake", 4, self.root, failed)
        roster = (self.root / "manifest.csv").read_text(encoding="utf-8")
        self.assertEqual(len(roster.splitlines()), 25)
        self.assertFalse((self.root / "report.txt").exists())

    def test_after_margin_shares_bursts_and_delivery(self):
        def observed(r):
            return r._replace(delivered=1, short_done=1, fallback=0, same_setup=1,
                              caller_identified=1, reached_intended=1, delivered_once=1,
                              early_filesent=0, idle_60s=1, time_s=10, false_filesent=0,
                              unintended_bytes=0, burst1_rung=1, burst1_named=1, burst1_decoded=1)

        blocks, rows = walk(plan.transfers("after_margin"), self.base, observed)
        path = self.root / "trial.csv"
        (self.root / "manifest.csv").write_text(plan.roster(blocks), encoding="utf-8")
        write_rows(path, rows)
        with patch.object(study, "interval", side_effect=lambda diffs, states: next(states)):
            report = runner.analyze("after_margin", self.root, [path], 1_093_054)
        self.assertIn("Q4 first_message pooled 400 0 0", report)
        self.assertIn("Q4 first message PASS", report)
        self.assertIn("Q5 PASS", report)
        self.assertNotIn("mean_s", report)
        self.assertEqual(report.count("Q4 first_message "), 16)

    def test_replay_keeps_failed_delivery_beside_passing_burst(self):
        def observed(row):
            short = study.arm(row) == (1, 1)
            delivered = int(not (short and row.seed == 1_089_000))
            return row._replace(delivered=delivered, short_done=int(short), fallback=0,
                                same_setup=1, caller_identified=1, reached_intended=1,
                                delivered_once=delivered, early_filesent=0, idle_60s=delivered,
                                time_s=10 * delivered, false_filesent=0, unintended_bytes=0,
                                burst1_rung=1, burst1_named=int(short), burst1_decoded=1)

        blocks, rows = walk(plan.transfers("after_margin"), self.base, observed)
        path = self.root / "trial.csv"
        roster = self.root / "manifest.csv"
        roster.write_text(plan.roster(blocks), encoding="utf-8")
        write_rows(path, rows)
        report = runner.analyze("after_margin", self.root, [path], 1_093_054)
        self.assertIn("Q4 first_message pooled 400 1 0", report)
        self.assertIn("Q4 first message FAIL", report)
        self.assertIn("Q5 PASS", report)
        replay = subprocess.run([sys.executable, "-I", "-B", study.__file__, "--state",
                                 "1093054", "--manifest", roster, path],
                                capture_output=True, text=True, check=True)
        self.assertEqual(replay.stdout, report)
        with self.assertRaisesRegex(ValueError, "phase"):
            runner.analyze("bursts", self.root, [path], 1_093_054)

    def test_replay_checks_the_plan_even_when_the_tables_match(self):
        def burst(row):
            return row._replace(short_done=1, fallback=0, burst1_named=1, burst1_decoded=1)

        blocks, _ = walk(plan.transfers("bursts"), self.base, burst)
        self.assertEqual(len(blocks), 400)
        first, second = blocks[:2]
        swapped = [first._replace(cell=second.cell), second._replace(cell=first.cell), *blocks[2:]]
        extra = blocks + [first._replace(start=blocks[-1].start + 1)]
        for name, changed, reason in (
                ("fit", [b._replace(start=b.start + 2000) for b in blocks], "validation stream"),
                ("shifted", [b._replace(start=b.start + 1) for b in blocks], "missing"),
                ("swapped", swapped, "missing"), ("early stop", blocks[:-1], "missing"),
                ("late stop", extra, "after the planned stop")):
            with self.subTest(name=name):
                rows = list(results(changed, self.base, burst))
                output = io.StringIO()
                with self.assertRaisesRegex(ValueError, reason), contextlib.redirect_stdout(output):
                    study.analyze(rows, 1_093_050, io.StringIO(plan.roster(changed)))
                self.assertFalse(output.getvalue())

    def test_exhausted_burst_range_is_a_valid_shortfall(self):
        blocks, rows = walk(plan.transfers("bursts"), self.base,
                            lambda row: row._replace(burst1_named=0))
        self.assertEqual(len(blocks), 2000)
        # Table order and manifest line grouping do not choose the schedule.
        with patch.object(study, "interval"), contextlib.redirect_stdout(io.StringIO()) as report:
            study.analyze(rows[::-1], 1_093_050, io.StringIO(plan.roster(blocks[::-1])))
        self.assertIn("Q5 INCONCLUSIVE", report.getvalue())

    def test_replay_requires_the_last_planned_topup(self):
        files = runner.drive("messages", "fake", 4, self.root, self.fake)
        roster = self.root / "manifest.csv"
        lines = roster.read_text(encoding="utf-8").splitlines()
        roster.write_text("\n".join(lines[:-1]) + "\n", encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "missing"):
            study.report(files[:-1], 1_093_000, roster)

    def test_replay_refuses_mixed_phases_before_any_verdict(self):
        blocks = [plan.Block(4096, "awgn_0", seed, 1) for seed in (1_086_000, 1_089_000)]
        path = self.root / "trial.csv"
        roster = self.root / "manifest.csv"
        roster.write_text(plan.roster(blocks), encoding="utf-8")
        write_rows(path, results(blocks, self.base, lambda row: row))
        replay = subprocess.run([sys.executable, "-I", "-B", study.__file__, "--state",
                                 "1093025", "--manifest", roster, path],
                                capture_output=True, text=True, check=False)
        self.assertEqual(replay.returncode, 1)
        self.assertIn("phase", replay.stderr)
        self.assertFalse(replay.stdout)

    def test_loss_is_not_offset_by_gain_and_either_arm_must_be_safe(self):
        _, rows = walk(plan.transfers("after_margin"), self.base,
                       lambda r: r._replace(delivered=1, short_done=1, fallback=0, burst1_named=1,
                                            unintended_bytes=0, false_filesent=0))
        rows[1] = rows[1]._replace(delivered=0)
        rows[2] = rows[2]._replace(delivered=0)
        rows[4] = rows[4]._replace(false_filesent=1)
        rows[7] = rows[7]._replace(unintended_bytes=1)
        with contextlib.redirect_stdout(io.StringIO()) as report:
            self.assertEqual(study.first_message(study.paired(rows)), study.FAIL)
        self.assertIn("Q4 first_message pooled 400 1 2", report.getvalue())

    def test_bootstrap_range_and_no_overwrite(self):
        command = [sys.executable, "-I", "-B", runner.__file__, "--phase", "messages",
                   "--tool", sys.executable, "--out", str(self.root), "--commit", "a" * 40]
        for state, code in [("1099999", 2), ("1093001", 2), ("1093000", 1)]:
            proc = subprocess.run(command + ["--state", state], capture_output=True, check=False)
            self.assertEqual(proc.returncode, code)
            self.assertFalse(proc.stdout)
        duplicate = command + ["--state", "1093000", "--state", "1093000"]
        self.assertEqual(subprocess.run(duplicate, capture_output=True).returncode, 2)
        self.assertFalse(list(self.root.iterdir()))


if __name__ == "__main__":
    unittest.main()
