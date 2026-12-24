"""Synthetic process records and clocks only. Never launch a modem."""

import csv
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
from threading import Barrier, Event, Lock
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare
import compare_batch
import run_plan as runner
from evidence import HZ, SETUP
from test_compare import save
from test_evidence import HEADER, ROW, example
from test_v1_evidence import files, frame, level


def checksum(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def emit(argv, **options):
    _, gen, kind, size, seed, band, fading, snr, dial, if_filter, costs, seconds, output = argv
    path = Path(output)
    path.mkdir()
    options["stdout"].write(b"captured output\n")
    options["stderr"].write(b"diagnostic\n")
    limit = int(seconds) * HZ
    row = dict(ROW, generation=gen, kind=kind, bytes=size, seed=seed, band=band, fading=fading,
               snr_db=snr, dial_hz=dial, if_filter=if_filter, limit=limit,
               costs=costs if gen == "v2" else "none", caller_up=HZ, peer_up=HZ,
               confirmed=9 * HZ, received=10 * HZ, elapsed=10 * HZ)
    if seed == "22" and gen == "v2":
        row.update(confirmed=-1, received=-1, confirmations=0, receipts=0,
                   elapsed=limit, matches=0, timeout=1, delivered=0)
    elif gen == "v2":
        row.update(confirmed=10 * HZ, received=9 * HZ)
    save(path / "call.csv", HEADER, [row.values()])
    if gen == "v1":
        files(path, [level()], [frame()])
        (path / "rx-a").mkdir()
        (path / "rx-b").mkdir()
        if kind == "file":
            (path / "sample.bin").write_bytes(bytes(int(size)))
            (path / "rx-b/sample.bin").write_bytes(bytes(int(size)))
    else:
        setup = dict(example(), seed=seed, kind=kind, costs=costs,
                     stream_bytes=146 if kind == "file" else 126)
        save(path / "v2.csv", SETUP, [setup.values()])
    return subprocess.CompletedProcess(argv, 0)


class PlanTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.base = Path(tmp.name).resolve()
        self.results, self.logs = self.base / "results", self.base / "logs"
        self.plan, self.binary = self.base / "plan.csv", self.base / "parity_call"
        self.adapter = self.base / runner.ADAPTER
        self.binary.write_bytes(b"inert test file")
        self.adapter.write_bytes(b"inert test adapter")
        self.rows = [["file", 100, "wide", "good", 5, 0, "none", "slowest", 30, i] for i in range(21, 26)]
        save(self.plan, compare.PLAN, self.rows)
        self.stopped = Event()
        clean = patch.dict(os.environ, {}, clear=True)
        clean.start()
        self.addCleanup(clean.stop)
        mock = patch.object(runner.subprocess, "run", side_effect=emit)
        self.process = mock.start()
        self.addCleanup(mock.stop)

    def args(self, *extra):
        return runner.arguments([str(self.plan), str(self.results), str(self.logs),
                                 "--binary", str(self.binary),
                                 "--binary-sha256", checksum(self.binary),
                                 "--adapter-sha256", checksum(self.adapter),
                                 "--plan-sha256", checksum(self.plan), *extra])

    def test_batch_order_and_resume_are_isolated_from_generation_pairs(self):
        def batch(argv, **options):
            _, mode, kind, size, seed, band, fading, snr, dial, if_filter, costs, _, output = argv
            out = Path(output)
            out.mkdir()
            call = [seed, band, fading, snr, dial, if_filter, costs, 30 * HZ, "short", 0, 4, 4, 2, 4, 20 * HZ, 0, 1]
            items = [["status", 20, 28], [kind, size, 128]]
            if mode == "v2-last":
                items.reverse()
            save(out / "batch.csv", compare_batch.HEADER,
                 [call + [i, *item, (9 + i * 10) * HZ, (10 + i * 10) * HZ]
                  for i, item in enumerate(items)])
            return subprocess.CompletedProcess(argv, 0)

        self.process.side_effect = batch
        self.assertTrue(runner.run(self.args("--batch"), self.stopped))
        self.assertTrue(runner.run(self.args("--batch", "--resume"), self.stopped))
        self.assertEqual([c.args[0][1] for c in self.process.call_args_list],
                         ["v2-first", "v2-last"] * 5)
        with self.assertRaises(ValueError):
            runner.run(self.args("--resume"), self.stopped)
        (self.results / "0/last/batch.csv").write_bytes(b"bad evidence")
        with self.assertRaises(ValueError):
            runner.run(self.args("--batch", "--resume"), self.stopped)
        self.assertEqual(self.process.call_count, 10)

    def test_batch_rejects_any_message_row_before_launch(self):
        for row in self.rows:
            row[0] = "message"
        save(self.plan, compare.PLAN, self.rows)
        with self.assertRaises(ValueError):
            runner.run(self.args("--batch"), self.stopped)
        self.process.assert_not_called()

    def test_batch_reserves_space_for_the_status_even_on_a_compressible_log(self):
        for row in self.rows:
            row[:2] = ["log", 2**24 - 55]
        save(self.plan, compare.PLAN, self.rows)
        with self.assertRaises(ValueError):
            runner.run(self.args("--batch"), self.stopped)
        self.process.assert_not_called()

    def test_interleaved_rows_keep_csv_order_logs_and_delivery_failures(self):
        rows = [r for a in self.rows for r in (a, ["message"] + a[1:5] + [-12.75] + a[6:])]
        save(self.plan, compare.PLAN, rows)
        self.assertTrue(runner.run(self.args(), self.stopped))
        for step, call in enumerate(self.process.call_args_list):
            i, arm = divmod(step, 2)
            gen = ("v1", "v2")[arm]
            logs = self.logs / str(i) / gen
            argv = [str(self.binary), gen, rows[i][0], "100", str(rows[i][-1]), "wide", "good",
                    "5.0", str(float(rows[i][5])), "none", "slowest", "30",
                    str(self.results / str(i) / gen)]
            self.assertEqual(call.args[0], argv)
            self.assertEqual(json.loads((logs / "exit.json").read_bytes()), {"exit": 0, "argv": argv})
            self.assertEqual((logs / "stdout").read_bytes(), b"captured output\n")
            self.assertEqual((logs / "stderr").read_bytes(), b"diagnostic\n")
        self.assertEqual(self.process.call_count, 2 * len(rows))
        out = self.base / "summary.csv"
        compare.compare(self.plan, self.results, out)
        with out.open(encoding="utf-8", newline="") as data:
            self.assertEqual([row["loss_seeds"] for row in csv.DictReader(data)], ["22", "22"])

    def test_bounded_independent_pairs(self):
        active, lock, barrier = set(), Lock(), Barrier(2, timeout=10)

        def parallel(argv, **options):
            seed = argv[4]
            if argv[1] == "v1":
                with lock:
                    active.add(seed)
                    self.assertLessEqual(len(active), 2)
                if seed in ("21", "22"):
                    barrier.wait()
            else:
                with lock:
                    active.remove(seed)
            return emit(argv, **options)

        self.process.side_effect = parallel
        self.assertTrue(runner.run(self.args("--jobs", "2"), self.stopped))
        self.assertEqual(self.process.call_count, 10)
        self.assertFalse(active)

    def pause(self):
        def stop(argv, **options):
            self.stopped.set()
            return emit(argv, **options)

        self.process.side_effect = stop
        self.assertFalse(runner.run(self.args(), self.stopped))
        self.assertEqual(self.process.call_count, 2)
        self.process.reset_mock()
        self.process.side_effect = emit
        self.stopped.clear()

    def test_pausing_finishes_active_pair_resume_never_repeats_it(self):
        self.pause()
        with self.assertRaises(ValueError):
            runner.run(self.args(), self.stopped)
        self.assertTrue(runner.run(self.args("--resume"), self.stopped))
        self.assertEqual(self.process.call_count, 8)
        self.assertEqual(self.process.call_args_list[0].args[0][4], "22")
        self.assertTrue(runner.run(self.args("--resume"), self.stopped))
        self.assertEqual(self.process.call_count, 8)

    def test_changed_pins_even_when_rehashed_are_not_the_same_experiment(self):
        self.pause()
        for path in (self.plan, self.binary, self.adapter):
            old = path.read_bytes()
            path.write_bytes(old.replace(b"good", b"poor") if path == self.plan else old + b"x")
            with self.assertRaisesRegex(ValueError, "inputs.json"):
                runner.run(self.args("--resume"), self.stopped)
            path.write_bytes(old)
        self.process.assert_not_called()

    def test_changed_but_readable_evidence_or_logs_prevent_resume(self):
        self.pause()
        for path in (self.results / "0/v2/call.csv", self.results / "0/v1/rx-b/sample.bin",
                     self.logs / "0/v1/stderr",
                     self.logs / "0/v2/exit.json"):
            old = path.read_bytes()
            path.write_bytes(old.replace(b"\r\n", b"\n") if path.suffix == ".csv" else old + b" ")
            with self.assertRaisesRegex(ValueError, "mismatched record"):
                runner.run(self.args("--resume"), self.stopped)
            path.write_bytes(old)
        (self.results / "0/v1/levels.csv").unlink()
        with self.assertRaises((ValueError, OSError)):
            runner.run(self.args("--resume"), self.stopped)
        self.process.assert_not_called()

    def test_interruption_in_a_call_leaves_partial_pair_and_blocks_retry(self):
        self.process.side_effect = KeyboardInterrupt
        with self.assertRaises(KeyboardInterrupt):
            runner.run(self.args(), self.stopped)
        self.assertIsNone(json.loads((self.logs / "0/v1/exit.json").read_bytes())["exit"])
        with self.assertRaises(ValueError):
            runner.run(self.args("--resume"), self.stopped)
        self.assertEqual(self.process.call_count, 1)

    def test_nonzero_process_exit_is_archived_and_halts_even_with_records(self):
        def bad_exit(argv, **options):
            result = emit(argv, **options)
            result.returncode = 4
            return result

        self.process.side_effect = bad_exit
        with self.assertRaisesRegex(ValueError, "exited 4"):
            runner.run(self.args(), self.stopped)
        self.assertEqual(json.loads((self.logs / "0/v1/exit.json").read_bytes())["exit"], 4)
        self.assertFalse((self.logs / "0.json").exists())
        self.assertEqual(self.process.call_count, 1)

    def test_change_to_adapter_halts_before_candidate(self):
        def replace_adapter(argv, **options):
            self.adapter.write_bytes(b"different adapter")
            return emit(argv, **options)

        self.process.side_effect = replace_adapter
        with self.assertRaisesRegex(ValueError, "wrong adapter SHA-256"):
            runner.run(self.args(), self.stopped)
        self.assertEqual(self.process.call_count, 1)
        self.assertFalse((self.logs / "0.json").exists())

    def test_wrong_peer_evidence_halts_the_plan(self):
        def mismatch(argv, **options):
            changed = argv[:]
            if argv[1] == "v2":
                changed[4] = "22"
            return emit(changed, **options)

        self.process.side_effect = mismatch
        with self.assertRaisesRegex(ValueError, "case does not match plan"):
            runner.run(self.args(), self.stopped)
        self.assertEqual(self.process.call_count, 2)
        self.assertFalse((self.logs / "0.json").exists())

    def test_rejects_bad_pins_overrides_and_invalid_plans_before_start(self):
        for name in ("plan_sha256", "binary_sha256", "adapter_sha256"):
            args = self.args()
            setattr(args, name, "0" * 64)
            with self.assertRaisesRegex(ValueError, "SHA-256"):
                runner.run(args, self.stopped)
        for name in ("uLtRa_Test", "LD_LIBRARY_PATH", "DYLD_INSERT_LIBRARIES"):
            with patch.dict(os.environ, {name: "override"}), self.assertRaises(ValueError):
                runner.run(self.args(), self.stopped)
        save(self.plan, compare.PLAN, self.rows + [self.rows[0]])
        with self.assertRaisesRegex(ValueError, "duplicate seed"):
            runner.run(self.args(), self.stopped)
        self.assertFalse(self.logs.exists() or self.results.exists())
        self.process.assert_not_called()

    def test_missing_adapter_or_nested_logs(self):
        self.logs = self.results / "logs"
        with self.assertRaisesRegex(ValueError, "separate"):
            self.args()
        self.logs = self.base / "logs"
        args = self.args()
        self.adapter.unlink()
        with self.assertRaises(OSError):
            runner.run(args, self.stopped)
        self.process.assert_not_called()


if __name__ == "__main__":
    unittest.main()
