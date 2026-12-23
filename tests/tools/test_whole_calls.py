"""End-to-end checks for whole-call reports using the production sweep executable."""

import csv
from functools import partial
import math
from pathlib import Path
from shutil import copytree
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


sys.path.insert(0, str(Path(__file__).resolve().parent))
from whole_call_fixtures import (SweepCase, before_data, delivery, sweep,  # noqa: E402
                                 sweep_result, update_rows)
from check_call_pair import check_start, check_transfer, transfer_bps  # noqa: E402

CHECKER = Path(__file__).with_name("check_call_pair.py")


class SweepPlan(SweepCase):
    def test_file_limit_applies_before_any_seed_runs(self):
        # A 24-bit stream offset leaves eight bytes for the raw item header.
        too_large = {"file-bytes": str((1 << 24) - 8 + 1)}
        run_arm(self.folder, 2, **too_large)
        run_arm(self.folder, 2, arm=None, rung=None, out=None, **too_large)
        self.assertFalse(self.folder.exists())

    def test_a_run_names_its_radios_first(self):
        named = {"dial-hz": "7.3", "clock-ppm": "100", "vox": "1"}
        for case, radios in (({"vox": "0"}, "dial 0 Hz, clocks 0 ppm apart, keying ptt"),
                             (named, "dial 7.3 Hz, clocks 100 ppm apart, keying vox")):
            with self.subTest(case=case):
                folder = self.folder.with_name("vox" + case["vox"])
                result = sweep_result(run_arm.args[0], folder, **case)
                self.assertEqual(result.stderr.splitlines()[0], "transfer_sweep: " + radios)

    def test_a_failed_setup_still_reports_the_complete_raw_item(self):
        run_arm(self.folder, **{"file-bytes": "65536"})
        with (self.folder / "calls.csv").open(newline="") as source:
            sizes = {(row["delivered_bytes"], row["stream_bytes"], row["header_bytes"],
                      row["item_bytes"], row["sent_path"])
                     for row in csv.DictReader(source)}
        self.assertEqual(sizes, {("0", "0", "8", "65544", "")})

    def test_rejects_an_unsupported_or_ambiguous_plan(self):
        for case in ({"geometry": "mid"}, {"if-filter": "1250"},
                     {"geometry": "narrow", "rung": "3"}, {"rung": "14"}, {"rung": None},
                     {"rung": "260"}, {"seeds": "4"}, {"seed": "54197"},
                     {"seed": "55400"}, {"seeds": str(2**64 - 1)}, {"arm": "auto"},
                     {"arm": None}, {"snr-db": "3,3"}, {"out": None},
                     {"snr-ba-db": "26"}, {"direction": "ab,ab"}, {"level": "1:0,0:-3"},
                     {"timeline": "2"}):
            with self.subTest(case=case):
                run_arm(self.folder, 2, **case)
                self.assertFalse(self.folder.exists())

    def test_whole_calls_require_a_single_call(self):
        for case in ({"short-attempts": "1"}, {"short-attempts": "1,-1"},
                     {"short-attempts": "1,1", "contention": "crossed"},
                     {"arm": "commands", "contention": "two_calls"}):
            run_arm(self.folder, 2, **case)
            self.assertFalse(self.folder.exists())

    def check_attempts(self, attempt):
        # B calls A. The summary names roles even when the call ends before setup.
        run_arm(self.folder, arm="commands", direction="ba", **{"short-attempts": attempt})
        with (self.folder / "summary.csv").open(newline="") as stream:
            plans = {(r["caller_short"], r["callee_short"]) for r in csv.DictReader(stream)}
        self.assertEqual(plans, {tuple((attempt or "0,0").split(","))})
        with (self.folder / "calls.csv").open(newline="") as stream:
            flags = {(r["short_done"], r["fallback"]) for r in csv.DictReader(stream)}
        self.assertEqual(flags, {("0", "0")})

    def test_default_attempts(self):
        self.check_attempts(None)

    def test_no_short_attempts(self):
        self.check_attempts("0,0")

    def test_one_attempt_at_each_end(self):
        self.check_attempts("1,1")

    def test_only_caller_attempts(self):
        self.check_attempts("1,0")

    def test_only_callee_attempts(self):
        self.check_attempts("0,1")

    def test_caller_has_more_attempts_than_callee(self):
        self.check_attempts("2,1")

    def test_fade_and_wish_options(self):
        for value in ("0:5", "1:0", "1:3", "3:5,2:6", "1:5,", "1:5:6", "1:260",
                      "4294967297:4", "-1:4", "1.0:4"):
            with self.subTest(wish=value):
                run_arm(self.folder, 2, wish=value)
                self.assertFalse(self.folder.exists())
        run_arm(self.folder, 2, arm="commands", wish="1:5")
        for value in ("-1:60", "3", "3:0", "3:nan", "inf:1", "3:60:2", "3:60,", "3:1e80"):
            with self.subTest(fade=value):
                run_arm(self.folder, 2, **{"slow-fade": value})
                self.assertFalse(self.folder.exists())
        run_arm(self.folder, 2, level="0:1", **{"slow-fade": "3:60"})
        run_arm(self.folder, wish="1:5,3:4", **{"snr-db": "3"})
        with (self.folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual(row["policy"], "scripted 1:5 3:4")
        with (self.folder / "calls.csv").open(newline="") as stream:
            labels = {(call["arm"], call["policy"]) for call in csv.DictReader(stream)}
        self.assertEqual(labels, {("hold", row["policy"])})

    def test_ofdm_window_follows_the_geometry_on_both_arms(self):
        for arm in ("hold", "commands"):
            with self.subTest(arm=arm):
                root = self.folder.with_name(arm)
                run_arm(root, 2, arm=arm, **{"ofdm-window": "8"})
                self.assertFalse(root.exists())
                run_arm(root, arm=arm)
                with (root / "summary.csv").open(newline="") as stream:
                    self.assertEqual({row["ofdm_window"] for row in csv.DictReader(stream)},
                                     {"13"})

    def test_a_narrow_call_names_its_band_and_filter(self):
        run_arm(self.folder, geometry="narrow", **{"snr-db": "3", "if-filter": "1250,1750"})
        for name in ("summary.csv", "calls.csv"):
            with (self.folder / name).open(newline="") as stream:
                rows = list(csv.DictReader(stream))
            self.assertEqual({row["geometry"] for row in rows}, {"narrow 1250-1750 Hz"})
        with (self.folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual((row["ofdm_window"], row["occupied_hz"]), ("2", "492.1875"))


class SweepPaths(SweepCase):
    def test_reciprocal_fade_follows_the_cell_across_arms_and_jobs(self):
        traces = {}
        for arm, snrs, workers in (("hold", "3,6", "1"), ("commands", "6,3", "2")):
            root = self.folder.with_name(arm)
            run_arm(root, arm=arm, jobs=workers, direction="ba",
                    **{"slow-fade": "3:60", "snr-db": snrs, "snr-ba-db": "7"})
            with (root / "calls.csv").open(newline="") as stream:
                calls = list(csv.DictReader(stream))
            with (root / "summary.csv").open(newline="") as stream:
                summary = list(csv.DictReader(stream))
            policy = "no_receiver_commands" if arm == "hold" else "provisional"
            for row in calls + summary:
                self.assertEqual((row["arm"], row["policy"]), (arm, policy))
                self.assertEqual(row["level_ab"], "slow-fade 3:60")
                self.assertEqual(row["level_ba"], row["level_ab"])
            traces[arm] = {(c["snr_db"], c["seed"]): c["level_trace"] for c in calls}
            self.assertEqual(len(set(traces[arm].values())), 10)
            for cell in summary:
                levels = []
                for call in calls:
                    if call["snr_db"] == cell["snr_db"]:
                        points = [p.split(":") for p in call["level_trace"].split()]
                        self.assertEqual([t for t, _ in points], ["0", "1"])
                        levels.extend(float(db) for _, db in points)
                band = float(cell["occupied_hz"])
                ceiling = band * math.log2(1 + 3000 / band * 10 ** ((7 + max(levels)) / 10))
                self.assertAlmostEqual(float(cell["shannon_bps"]), ceiling)
        self.assertEqual(traces["hold"], traces["commands"])

    def test_writes_only_the_two_tables_without_a_timeline(self):
        run_arm(self.folder)
        self.assertEqual({p.name for p in self.folder.iterdir()}, {"summary.csv", "calls.csv"})
        with (self.folder / "calls.csv").open(newline="") as stream:
            calls = list(csv.DictReader(stream))
        self.assertEqual(len(calls), 10)
        for call in calls:
            # 0.02 s: no burst settles, so no climb and no rung.
            for field in ("climbs", "judged_climbs", "failed_climbs", "repeated_climbs",
                          "drops", "failed_climb_cost_bytes", "repeated_climb_cost_bytes"):
                self.assertEqual(call[field], "0", field)
            self.assertEqual(call["settled_rungs"], "")
            self.assertEqual((call["picked_rung"], call["first_sent_rung"]), ("", ""))


class SweepAudit(SweepCase):
    def test_audit_is_identical_with_and_without_timeline_and_parallel_workers(self):
        other = self.folder.with_name("parallel")
        timeout = {"timeout-s": "0.017"}  # 816 samples, even when the product rounds up
        lines = run_arm(self.folder, jobs="1", **timeout)
        self.assertEqual(lines, run_arm(other, jobs="3", timeline="1", **timeout))
        expected = [f"audit row={row} seed={seed} call={seed-1000} pass elapsed_s={0.017:.17g}"
                    for row in (0, 1) for seed in range(1001, 1006)]
        self.assertEqual(lines, expected)
        for name in ("calls.csv", "summary.csv"):
            self.assertEqual((self.folder / name).read_bytes(), (other / name).read_bytes())
        with (other / "summary.csv").open(newline="") as stream:
            for row, summary in enumerate(csv.DictReader(stream)):
                self.assertEqual((summary["audit_calls"], summary["audit_invalid"]), ("5", "0"))
                pooled = {k: 0 for k in summary if k.startswith("audit_") and k.endswith("_samples")}
                for seed in range(1001, 1006):
                    end = 0
                    with (other / f"timeline-{row}-{seed}.csv").open(newline="") as log:
                        for span in csv.DictReader(log):
                            self.assertEqual(end, int(span["start"]))
                            self.assertGreater(int(span["end"]), end)
                            pooled[f"audit_{span['category']}_samples"] += int(span["end"]) - end
                            end = int(span["end"])
                    self.assertEqual(end, 816)
                self.assertEqual(pooled, {k: int(summary[k]) for k in pooled})

    def test_records_custom_seed_block_and_radio_settings(self):
        run_arm(self.folder, arm="commands", seed="1397", vox="1", direction="ba",
                level="0:0,1:-6", timeline="1", **{"snr-db": "3", "snr-ba-db": "-2", "dial-hz": "7.3",
                                     "clock-ppm": "100"})
        with (self.folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual((row["first_seed"], row["seeds"]), ("1397", "5"))
        self.assertTrue((self.folder / "0-1401.csv").is_file())
        self.assertEqual(float(row["dial_hz"]), 7.3)
        self.assertEqual(float(row["clock_ppm"]), 100)
        self.assertEqual(row["keying"], "vox")
        # The cell: B sends at -2 dB, A answers at 3 dB, the script both ways.
        cell = {"direction": "ba", "level_ab": "0:0 1:-6", "level_ba": "0:0 1:-6"}
        with (self.folder / "calls.csv").open(newline="") as stream:
            calls = list(csv.DictReader(stream))
        self.assertEqual(len(calls), 5)
        for record in (row, *calls):
            self.assertEqual({key: record[key] for key in cell}, cell)
            self.assertEqual((float(record["snr_db"]), float(record["snr_ba_db"])), (3, -2))
        self.assertEqual({call["geometry"] for call in calls}, {"wide"})
        self.assertEqual({call["level_trace"] for call in calls}, {"none"})


class WholeCalls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Run both real arms once. Each checker test mutates its own copies,
        # so it need not build a pair of stations for every seed again.
        directory = TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.root = Path(directory.name)
        run_arm(cls.root / "a", 3, require="1", jobs="1", timeline="1")
        run_arm(cls.root / "b", arm="commands", timeline="1")

    def copy_pair(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = Path(directory.name)
        return (copytree(self.root / "a", root / "a"),
                copytree(self.root / "b", root / "b"))

    def test_failed_calls_cost_airtime_and_leave_identical_logs(self):
        left, right = self.copy_pair()
        names = {f"{row}-{seed}.csv" for row in (0, 1) for seed in range(1001, 1006)}
        names |= {"timeline-" + name for name in names}
        for root in (left, right):
            self.assertEqual({path.name for path in root.iterdir()},
                             names | {"summary.csv", "calls.csv"})
        self.assertIn("logs=on", self.check_pair(left, right))
        with (left / "calls.csv").open(newline="") as stream:
            calls = list(csv.DictReader(stream))
        self.assertEqual(len(calls), 10)
        for call in calls:
            self.assertEqual(call["level_trace"], "none")
            self.assertEqual((call["connect_s"], call["transfer_s"]), ("", ""))
            self.assertEqual((call["picked_rung"], call["first_sent_rung"]), ("", ""))
            self.assertEqual(float(call["elapsed_s"]), 0.02)
            self.assertEqual(int(call["delivered_bytes"]), 0)
            # Without the path options: A sends, one SNR both ways, no script.
            self.assertEqual((call["direction"], call["level_ab"], call["level_ba"],
                              call["geometry"]), ("ab", "none", "none", "wide"))
            self.assertEqual(call["snr_ba_db"], call["snr_db"])
        with (left / "summary.csv").open(newline="") as stream:
            cells = list(csv.DictReader(stream))
        self.assertEqual(len(cells), 2)
        self.assertEqual(sum(int(cell["worst"]) for cell in cells), 1)
        for cell in cells:
            self.assertEqual(cell["geometry"], "wide")
            self.assertEqual(cell["ofdm_window"], "13")
            self.assertEqual(cell["keying"], "ptt")
            for field in ("dial_hz", "clock_ppm", "mean_bps", "pooled_bps"):
                self.assertEqual(float(cell[field]), 0, field)
            self.assertEqual(int(cell["timeout_samples"]), 960)
            self.assertEqual(int(cell["failures"]), 5)
            self.assertEqual(cell["transfer_bps"], "")
            self.assertAlmostEqual(float(cell["failed_s"]), 0.1)
            self.assertEqual(cell["policy"], "no_receiver_commands")
        previous = (left / "summary.csv").read_bytes()
        run_arm(left, 2, arm="commands")
        self.assertEqual((left / "summary.csv").read_bytes(), previous)

    def test_a_missing_pair_of_logs_cannot_disable_verification_for_one_seed(self):
        for name in ("0-1001.csv", "1-1005.csv"):
            with self.subTest(name=name):
                left, right = self.copy_pair()
                for folder in (left, right):
                    (folder / name).unlink()
                    (folder / ("timeline-" + name)).unlink()
                self.check_pair(left, right, name + " inconsistent logs")

    def test_without_logs_the_checker_identifies_a_tables_only_comparison(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            for log in folder.glob("*-*.csv"):
                log.unlink()
        self.assertIn("logs=off", self.check_pair(left, right))

    def test_identical_station_logs_can_hide_different_ack_commands(self):
        left, right = self.copy_pair()
        name = "timeline-0-1001.csv"
        for folder, command in ((left, 0), (right, 5)):
            update_rows(folder / name, detail=f"epoch=0 group=2 mask=0 command={command} valid=1")
        self.check_pair(left, right, name)

    def test_identical_calls_accept_a_two_hour_slow_fade(self):
        left, right = self.copy_pair()
        seconds = 7200
        trace = " ".join(f"{i}:0.1234567890123456" for i in range(seconds + 1))
        self.assertGreater(len(trace), 131072)  # CPython's default field limit
        levels = {"level_ab": "slow-fade 3:60", "level_ba": "slow-fade 3:60"}
        for folder in (left, right):
            update_rows(folder / "summary.csv", timeout_samples=48000 * seconds,
                        failed_s=5 * seconds, **levels)
            update_rows(folder / "calls.csv", elapsed_s=seconds, level_trace=trace, **levels)
        self.check_pair(left, right)

    def test_identical_static_calls_still_require_the_trace_marker(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            update_rows(folder / "calls.csv", level_trace="")
        self.check_pair(left, right, "level_trace")

    def test_the_pair_check_rejects_idle_time_even_if_both_reports_agree(self):
        left, right = self.copy_pair()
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
                                capture_output=True, text=True)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
            return result.stdout
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)

    def test_identical_invalid_audits_do_not_prove_a_good_pair(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            update_rows(folder / "summary.csv", audit_calls=5, audit_invalid=1)
        self.check_pair(left, right, "invalid air audit")

    def test_identical_outcomes_still_require_the_right_arm(self):
        left, right = self.copy_pair()
        a, b = left / "calls.csv", right / "calls.csv"
        hold, commands = a.read_bytes(), b.read_bytes()
        a.write_bytes(commands)
        b.write_bytes(hold)
        self.check_pair(left, right, "wrong call arm")
        a.write_bytes(hold)
        self.check_pair(left, right, "wrong call arm")
        # One misplaced record in the second cell, after a complete matched cell.
        rows = commands.splitlines(keepends=True)
        rows[-1] = hold.splitlines(keepends=True)[-1]
        b.write_bytes(b"".join(rows))
        self.check_pair(left, right, "wrong call arm")

    def test_each_arm_must_identify_its_calls(self):
        for which, value in (("arm", "hold"), ("policy", "no_receiver_commands")):
            left, right = self.copy_pair()
            update_rows(right / "calls.csv", **{which: value})
            self.check_pair(left, right, f"wrong call {which}")

    def test_identical_calls_cannot_connect_after_the_verdict(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            update_rows(folder / "calls.csv", connect_s=0.021)
        self.check_pair(left, right, "connect_s")

    def test_identical_empty_logs_do_not_prove_matching_radios(self):
        for key, value in (("dial_hz", 7.3), ("clock_ppm", 100), ("keying", "vox")):
            with self.subTest(key=key):
                left, right = self.copy_pair()
                update_rows(right / "summary.csv", **{key: value})
                self.check_pair(left, right, "different summaries")

    def test_compare_verdicts_on_the_air_clock(self):
        # Opposite 50 ppm card offsets. Both verdicts fall at air sample 20000.
        left, right = self.copy_pair()
        seconds = 20000 / 48000
        for folder in (left, right):
            update_rows(folder / "summary.csv", clock_ppm=100, timeout_samples=20000,
                        failed_s=5 * seconds)
            update_rows(folder / "calls.csv", elapsed_s=seconds)
            (folder / "0-1001.csv").write_text(
                "sample,station,event,rung,epoch,file_begin,file_end\n"
                "19999,A,transfer_failed,,,,\n20001,B,transfer_failed,,,,\n",
                encoding="utf-8")
        self.check_pair(left, right)
        # Without the clock correction the receiver is one sample late.
        for folder in (left, right):
            update_rows(folder / "summary.csv", clock_ppm=0)
        self.check_pair(left, right, "idle time")

    def test_a_swapped_call_ends_at_its_sender_s_verdict(self):
        # B's call failure at sample 100 ends every call only when B sends.
        left, right = self.copy_pair()
        seconds = 100 / 48000
        for folder in (left, right):
            update_rows(folder / "summary.csv", failed_s=5 * seconds)
            update_rows(folder / "calls.csv", elapsed_s=seconds)
            for log in folder.glob("[0-9]*-*.csv"):
                log.write_text("sample,station,event,rung,epoch,file_begin,file_end\n"
                               "100,B,call_failed,,,,\n", encoding="utf-8")
        self.check_pair(left, right, "timeout")
        for folder in (left, right):
            update_rows(folder / "summary.csv", direction="ba")
            update_rows(folder / "calls.csv", direction="ba")
        self.check_pair(left, right)

    def test_incomplete_call_must_charge_the_actual_timeout(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            update_rows(folder / "summary.csv", timeout_samples=961)
        self.check_pair(left, right, "timeout")

    def test_only_the_callers_connection_can_explain_a_pick(self):
        cases = ((False, 0, None), (True, 20000, None), (False, 20000, "connection"),
                 (True, 0, "connection"), (True, 20001, "connection"))
        for direction in ("ab", "ba"):
            for connected, reported, error in cases:
                with self.subTest(direction=direction, connected=connected, reported=reported):
                    left, right = self.copy_pair()
                    for folder in (left, right):
                        before_data(folder, direction, connected, reported)
                    self.check_pair(left, right, error)

    def check_credit(self, direction, credit, events, error=None):
        left, right = self.copy_pair()
        for folder in (left, right):
            delivery(folder, direction, credit, events)
        self.check_pair(left, right, error)

    def test_the_transfer_span_is_the_senders_connected_to_its_file_sent(self):
        for direction, sender, peer in (("ab", "A", "B"), ("ba", "B", "A")):
            events = f"864000,{peer},file_received,,,,\n960000,{sender},file_sent,,,,\n"
            self.check_credit(direction, 1024, events)
            # A span that is not the sender's own; past the call's end (connected at 1 s of 20)
            # the row alone already refuses it.
            for seconds, error in ((18.99, "wrong transfer span"),
                                   (19.01, "transfer ends after the call")):
                with self.subTest(direction=direction, seconds=seconds):
                    left, right = self.copy_pair()
                    for folder in (left, right):
                        delivery(folder, direction, 1024, events)
                        update_rows(folder / "calls.csv", transfer_s=seconds)
                    self.check_pair(left, right, error)

    def test_a_first_burst_starts_the_transfer_before_the_connection(self):
        # The log has the key-down's end, 5 s; the span starts at its start, 4 s.
        def row(sample, station, event):
            return dict(sample=str(sample * 48000), station=station, event=event, rung="4")
        rates = {"A": 1 - 5e-5, "B": 1 + 5e-5}
        events = [row(3, "B", "connected"), row(5, "A", "data_sent"), row(7, "A", "connected"),
                  row(7, "A", "file_sent")]
        call = dict(connect_s=str(4 / rates["A"]), transfer_s=str(3 / rates["A"]),
                    first_sent_rung="4")
        check_start(events, call, "A", rates, "call")
        check_transfer(events, call, "A", rates, "call")
        for start, span, error in ((5.5, 1.5, "outside its first burst"),
                                   (4, 0.5, "wrong transfer span")):
            with self.subTest(start=start), self.assertRaisesRegex(ValueError, error):
                check_transfer(events, dict(call, connect_s=str(start), transfer_s=str(span)),
                               "A", rates, "call")
        with self.assertRaisesRegex(ValueError, "wrong connection time"):
            check_start([events[0], events[2], events[1]], call, "A", rates, "call")

    def test_the_transfer_rate_is_recomputed_from_the_spans(self):
        # Two summaries agreeing on a wrong rate passed. 409.6 bps is the whole-call rate (20 s);
        # the transfer rate is 8 * 1024 bytes over the 19 s spans.
        events = "864000,B,file_received,,,,\n960000,A,file_sent,,,,\n"
        for rate, error in ((8 * 1024 / 19, None), (409.6, "wrong transfer rate"),
                            ("", "wrong transfer rate")):
            with self.subTest(rate=rate):
                left, right = self.copy_pair()
                for folder in (left, right):
                    delivery(folder, "ab", 1024, events)
                    update_rows(folder / "summary.csv", transfer_bps=rate)
                self.check_pair(left, right, error)
        # No delivery: the rate is blank, never a number.
        left, right = self.copy_pair()
        for folder in (left, right):
            delivery(folder, "ab", 0, "")
            update_rows(folder / "summary.csv", transfer_bps=1)
        self.check_pair(left, right, "wrong transfer rate")

    def test_the_transfer_rate_pools_the_spans(self):
        # Spans of 8, 5 and 3 s: 2,400 bits over 16 s is 150 bps; the mean of the rates is not.
        cell = [{"delivered_bytes": "100", "transfer_s": str(span)} for span in (8, 5, 3)]
        cell.append({"delivered_bytes": "0", "transfer_s": ""})
        self.assertEqual(transfer_bps(cell), 150)
        self.assertIsNone(transfer_bps(cell[3:]))

    def test_a_timeout_cannot_hide_the_logged_first_transmission(self):
        self.check_credit("ba", 0, "96000,B,data_sent,4,,,\n", "first DATA rung disagrees")

    def test_only_whole_files_can_count(self):
        events = "864000,B,file_received,,,,\n960000,A,file_sent,,,,\n"
        for credit in (1023, 1025):
            with self.subTest(credit=credit):
                self.check_credit("ab", credit, events, "invalid delivery size")
        # Even with both verdicts the file contents might not have matched.
        self.check_credit("ab", 0, events)

    def test_delivery_requires_both_roles_and_no_failure(self):
        for direction, sender, peer in (("ab", "A", "B"), ("ba", "B", "A")):
            sent = f"960000,{sender},file_sent,,,,\n"
            received = f"864000,{peer},file_received,,,,\n"
            self.check_credit(direction, 1024, received + sent)
            for events in (sent, received, f"960000,{sender},call_failed,,,,\n",
                           f"864000,{peer},disconnected,,,,\n" + sent,
                           f"864000,{sender},file_received,,,,\n960000,{peer},file_sent,,,,\n",
                           received + sent + f"960000,{peer},transfer_failed,,,,\n",
                           received + sent + f"960000,{sender},transfer_failed,,,,\n"):
                with self.subTest(direction=direction, events=events):
                    self.check_credit(direction, 1024, events, "unconfirmed delivery")


if __name__ == "__main__":
    if sys.argv[1:] == ["--list-plan"]:
        names = unittest.defaultTestLoader.getTestCaseNames(SweepPlan)
        print(";".join(f"SweepPlan.{name}" for name in names))
    else:
        run_arm = partial(sweep, Path(sys.argv.pop(1)).resolve())
        unittest.main()
