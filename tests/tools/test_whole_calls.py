"""End-to-end checks for whole-call reports using the production sweep executable."""

import csv
from pathlib import Path
from shutil import copytree
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(sys.argv.pop(1)).resolve()
CHECKER = Path(__file__).with_name("check_call_pair.py")


def run_arm(folder, status=0, **overrides):
    options = {"arm": "hold", "rung": "4", "snr-db": "-12,3", "jobs": "2",
               "timeout-s": "0.02", "out": str(folder)}
    options.update(overrides)
    args = [str(PROGRAM)]
    for name, value in options.items():
        if value is not None:
            args += ["--" + name, value]
    result = subprocess.run(args, capture_output=True, text=True, timeout=30)
    if result.returncode != status:
        raise AssertionError(f"{args} exited {result.returncode}, expected {status}"
                             f"\n{result.stderr}")


def update_rows(path, **fields):
    with path.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
        writer.writeheader()
        for row in rows:
            writer.writerow({**row, **fields})


class SweepPlan(unittest.TestCase):
    def setUp(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.folder = Path(directory.name) / "out"

    def test_rejects_an_unsupported_or_ambiguous_plan(self):
        for case in ({"geometry": "narrow"}, {"rung": "3"}, {"rung": None},
                     {"rung": "260"}, {"seeds": "4"}, {"seed": "54197"},
                     {"seed": "55400"}, {"seeds": str(2**64 - 1)}, {"arm": "auto"},
                     {"arm": None}, {"snr-db": "3,3"}, {"out": None},
                     {"rx-gain-db": "nan"}, {"rx-gain-db": "1e6"}, {"rx-gain-db": "-1e6"},
                     {"arm": None, "out": None, "rung": None, "rx-gain-db": "10"}):
            with self.subTest(case=case):
                run_arm(self.folder, 2, **case)
                self.assertFalse(self.folder.exists())

    def test_rejects_invalid_level_profiles_before_creating_output(self):
        for case in ({"qsb": "3,60", "levels": "0,0,1,0"}, {"qsb": "3,0"},
                     {"qsb": "3"}, {"qsb": "6,120"}, {"levels": "0,0,1"},
                     {"levels": "0,0,0,1"}, {"levels": "0,0,2,0,1,0"},
                     {"levels": "0,0,0.019,1"}, {"levels": "0.01,0,1,0"},
                     {"levels": "0,0,1,nan"}, {"levels": "0,0,1,1e30"},
                     {"arm": None, "rung": None, "out": None, "qsb": "3,60"}):
            with self.subTest(case=case):
                run_arm(self.folder, 2, **case)
                self.assertFalse(self.folder.exists())

    def test_slow_fade_uses_the_same_knots_across_workers_and_arms(self):
        repeat = self.folder.parent / "repeat"
        for folder, jobs in ((self.folder, 1), (repeat, 3)):
            run_arm(folder, jobs=str(jobs), fading="poor", qsb="3,60", **{"snr-db": "8"})
        with (repeat / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual(row["channel"], "poor/qsb-3-60")
        self.assertEqual(row["snr_reference"], "pep_over_noise_3khz")
        files = [repeat / f"levels-{seed}.csv" for seed in range(1001, 1006)]
        self.assertEqual(len({p.read_bytes() for p in files}), len(files))
        with files[0].open(newline="") as stream:
            knots = list(csv.DictReader(stream))
        self.assertEqual([float(row["time_s"]) for row in knots], [0, 1])
        self.assertNotEqual(knots[0]["level_db"], knots[1]["level_db"])
        pair = [sys.executable, "-I", "-B", CHECKER, self.folder, repeat]
        subprocess.run(pair, check=True, capture_output=True)
        original = files[0].read_bytes()
        files[0].write_bytes(files[1].read_bytes())
        result = subprocess.run(pair, capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("different levels", result.stderr)
        files[0].write_bytes(original)
        # Reuse the tables to exercise the comparator without another simulation.
        update_rows(repeat / "summary.csv", arm="commands", policy="ofdm_rate_commands")
        compare = [sys.executable, "-I", "-B", CHECKER.with_name("paired_calls.py"),
                   self.folder, repeat]
        subprocess.run([*compare, repeat.parent / "ok"], check=True, capture_output=True)
        files[0].write_bytes(files[1].read_bytes())
        result = subprocess.run([*compare, repeat.parent / "bad"], capture_output=True, text=True)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("different levels", result.stderr)
        self.assertFalse((repeat.parent / "bad").exists())

    def test_gain_after_noise_reaches_both_cards(self):
        # In the opening silence, +60 dB turns the 0.01 noise sigma into 10.
        # Full scale is then one tenth of a standard deviation on either card.
        run_arm(self.folder, qsb="3,60", **{"snr-db": "8", "rx-gain-db": "+60"})
        with (self.folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual((row["channel"], row["rx_gain_db"]), ("awgn/qsb-3-60", "60"))
        with (self.folder / "calls.csv").open(newline="") as stream:
            calls = list(csv.DictReader(stream))
        self.assertEqual(len(calls), 5)
        for call in calls:
            for key in ("a_clipped_samples", "b_clipped_samples"):
                self.assertTrue(0 < int(call[key]) < int(row["timeout_samples"]))
        repeat = copytree(self.folder, self.folder.parent / "repeat")
        update_rows(repeat / "summary.csv", rx_gain_db=10)
        result = subprocess.run([sys.executable, "-I", "-B", CHECKER, self.folder, repeat],
                                capture_output=True, text=True, timeout=10)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("different summaries", result.stderr)

    def test_explicit_levels_cover_the_air_timeout(self):
        run_arm(self.folder, levels="0,0,0.01,-6,0.02,0", **{"snr-db": "8"})
        with (self.folder / "levels-1001.csv").open(newline="") as stream:
            knots = [(float(r["time_s"]), float(r["level_db"])) for r in csv.DictReader(stream)]
        self.assertEqual(knots, [(0, 0), (0.01, -6), (0.02, 0)])

    def test_records_custom_seed_block_and_radio_settings(self):
        run_arm(self.folder, arm="commands", seed="1397", vox="1",
                **{"snr-db": "3", "dial-hz": "7.3", "clock-ppm": "100"})
        with (self.folder / "summary.csv").open(newline="") as stream:
            row, = csv.DictReader(stream)
        self.assertEqual((row["first_seed"], row["seeds"]), ("1397", "5"))
        self.assertTrue((self.folder / "0-1401.csv").is_file())
        self.assertEqual(float(row["dial_hz"]), 7.3)
        self.assertEqual(float(row["clock_ppm"]), 100)
        self.assertEqual(row["keying"], "vox")
        self.assertEqual(row["policy"], "no_receiver_commands")


class WholeCalls(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        # Run hold with both worker counts. Each checker test mutates its own copies,
        # so it need not build a pair of stations for every seed again.
        directory = TemporaryDirectory()
        cls.addClassCleanup(directory.cleanup)
        cls.root = Path(directory.name)
        run_arm(cls.root / "a", 3, require="1", jobs="1")
        run_arm(cls.root / "b")

    def copy_pair(self):
        directory = TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        root = Path(directory.name)
        return (copytree(self.root / "a", root / "a"),
                copytree(self.root / "b", root / "b"))

    def test_failed_calls_cost_airtime_and_leave_identical_logs(self):
        left, right = self.copy_pair()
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
            self.assertEqual(call["file_verdict"], "none")
            self.assertEqual((call["reread"], call["rescued"]), ("0", "0"))
        with (left / "summary.csv").open(newline="") as stream:
            cells = list(csv.DictReader(stream))
        self.assertEqual(len(cells), 2)
        self.assertEqual(sum(int(cell["worst"]) for cell in cells), 1)
        for cell in cells:
            self.assertEqual(cell["geometry"], "wide")
            self.assertEqual(cell["keying"], "ptt")
            self.assertEqual(float(cell["dial_hz"]), 0)
            self.assertEqual(float(cell["clock_ppm"]), 0)
            self.assertEqual(int(cell["timeout_samples"]), 960)
            self.assertEqual(int(cell["failures"]), 5)
            self.assertEqual(int(cell["corrupt_files"]), 0)
            self.assertEqual((cell["reread"], cell["rescued"]), ("0", "0"))
            self.assertAlmostEqual(float(cell["failed_s"]), 0.1)
            self.assertEqual(float(cell["mean_bps"]), 0)
            self.assertEqual(float(cell["pooled_bps"]), 0)
            self.assertEqual(cell["policy"], "no_receiver_commands")
        previous = (left / "summary.csv").read_bytes()
        run_arm(left, 2, arm="commands")
        self.assertEqual((left / "summary.csv").read_bytes(), previous)

    def set_file_outcome(self, pair, receiver, sender, delivered):
        # Small complete traces. The sender can give up even if B got the file.
        corrupt = receiver == "file_corrupt"
        trace = ("sample,station,event,turn,rx_burst,slots,rung,file_begin,file_end,"
                 "reread_attempted,reread_accepted,offset,length,disposition\n"
                 "48,A,connected,,,,,,,,,,,\n"
                 "100,A,data_sent,1,,1,4,,,,,,,\n100,A,member,1,,,,,,,,0,1032,\n"
                 "800,B,decoded,,,,,,,0,0,,,\n800,B,covered,,,,,0,1024,,,0,1032,\n"
                 f"800,B,{receiver},,,,,,,,,,,\n960,A,ack_disposition,1,,,,,,,,,,"
                 + ("applied\n" if delivered else "missed\n"))
        if delivered:
            trace += "960,A,acknowledged,1,,,,0,1024,,,0,1032,\n"
        for folder in pair:
            for path in folder.glob("*-*.csv"):
                path.write_text(trace + f"960,A,{sender},,,,,,,,,,,\n", encoding="utf-8")
            update_rows(folder / "calls.csv", sent_rungs="4=1", covered_bytes=1024,
                        file_verdict="corrupt" if corrupt else "exact", connect_s=0.001,
                        acknowledged_bytes=delivered, delivered_bytes=delivered)
            update_rows(folder / "summary.csv", pooled_bps=8 * delivered / 0.02,
                        failures=0 if delivered else 5, failed_s=0 if delivered else 0.1,
                        corrupt_files=5 if corrupt else 0, connect_s=0.001)

    def test_controller_comparison_verifies_both_verdicts_and_elapsed_time(self):
        left, right = self.copy_pair()
        self.set_file_outcome((left, right), "file_received", "file_sent", 1024)
        update_rows(right / "summary.csv", arm="commands", policy="ofdm_rate_commands")
        program = CHECKER.with_name("paired_calls.py")
        command = [sys.executable, "-I", "-B", program, left, right]
        good = subprocess.run([*command, left.parent / "ok"], capture_output=True, text=True,
                              timeout=10)
        self.assertEqual(good.returncode, 0, good.stderr)
        changes = ((left, "960,A,file_sent", "959,A,file_sent", "idle time"),
                   (right, "file_sent", "transfer_failed", "delivery disagrees"))
        for folder, old, new, error in changes:
            with self.subTest(arm=folder.name):
                path = folder / "0-1001.csv"
                original = path.read_text(encoding="utf-8")
                path.write_text(original.replace(old, new), encoding="utf-8")
                out = left.parent / ("bad-" + folder.name)
                result = subprocess.run([*command, out], capture_output=True, text=True, timeout=10)
                self.assertNotEqual(result.returncode, 0)
                self.assertIn(error, result.stderr)
                self.assertFalse(out.exists())
                path.write_text(original, encoding="utf-8")

    def test_identical_reports_cannot_claim_delivery_after_sender_failure(self):
        pair = self.copy_pair()
        self.set_file_outcome(pair, "file_received", "file_sent", 1024)
        self.check_pair(*pair)
        for folder in pair:
            path = folder / "0-1001.csv"
            path.write_text(path.read_text().replace("file_sent", "transfer_failed"))
        self.check_pair(*pair, "delivery disagrees with station verdicts")

    def test_exact_file_without_final_ack_is_still_a_failed_call(self):
        pair = self.copy_pair()
        self.set_file_outcome(pair, "file_received", "transfer_failed", 0)
        self.check_pair(*pair)
        for folder in pair:
            update_rows(folder / "calls.csv", file_verdict="none")
        self.check_pair(*pair, "wrong file verdict")

    def test_corrupt_file_is_counted_once_as_a_refusal(self):
        pair = self.copy_pair()
        self.set_file_outcome(pair, "file_corrupt", "transfer_failed", 0)
        self.check_pair(*pair)
        for folder in pair:
            update_rows(folder / "summary.csv", corrupt_files=0)
        self.check_pair(*pair, "wrong corrupt file count")

    def test_legacy_commands_label_only_counts_as_a_repeat_with_commands_off(self):
        pair = self.copy_pair()
        update_rows(pair[1] / "summary.csv", arm="commands")
        self.check_pair(*pair)
        update_rows(pair[1] / "summary.csv", policy="ofdm_rate_commands")
        self.check_pair(*pair, "different summaries")

    def test_only_settled_retries_accepted_by_wire_count_as_rescues(self):
        left, right = self.copy_pair()
        header = ("sample,station,event,turn,rx_burst,chirp_at,rung,epoch,decoded,failed,"
                  "reread,rescued,reread_attempted,reread_accepted\n")
        # The first burst never settles. The next has an ordinary decode,
        # two accepted retries (one refused by wire), and one failed retry.
        trace = ("100,B,descriptor,,,11,4,0,,,,,,\n"
                 "110,B,decoded,,,11,,,,,,,1,1\n"
                 "200,B,descriptor,,,22,4,0,,,,,,\n"
                 "210,B,decoded,,,22,,,,,,,0,0\n"
                 "220,B,decoded,,,22,,,,,,,1,1\n"
                 "230,B,decoded,,,22,,,,,,,1,1\n"
                 "240,B,failed,,,22,,,,,,,1,0\n"
                 "240,B,settled,,1,22,4,0,2,2,3,1,,\n")
        for root in (left, right):
            update_rows(root / "summary.csv", reread=15, rescued=5)
            update_rows(root / "calls.csv", reread=3, rescued=1)
            for path in root.glob("*-*.csv"):
                path.write_text(header + trace, encoding="utf-8")
        self.check_pair(left, right)
        for root in (left, right):
            # One accepted retry moves to the incomplete burst. A total
            # over the whole file would miss the wrong anchor.
            moved = trace.replace("220,B,decoded,,,22", "220,B,decoded,,,11")
            moved = moved.replace("2,2,3,1,,", "1,2,3,1,,")
            (root / "0-1001.csv").write_text(header + moved, encoding="utf-8")
        self.check_pair(left, right, "wrong reread count")

    def test_hold_requires_silence_on_the_command_field_in_both_logs(self):
        pair = self.copy_pair()
        for folder in pair:
            (folder / "0-1001.csv").write_text(
                "sample,station,event,ack_rung\n100,B,ack_sent,7\n", encoding="utf-8")
        self.check_pair(*pair, "command in hold arm")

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

    def test_matching_logs_must_account_for_each_turn_and_interval(self):
        left, right = self.copy_pair()
        header = "sample,station,event,turn,rx_burst,slots,rung,file_begin,file_end,offset,length\n"
        data = "100,A,data_sent,1,,1,4,,,,\n"
        complete = data + "100,A,member,1,,,,,,0,9\n200,A,ack_disposition,1,,,,,,,\n"
        covered = "300,B,covered,,1,,,0,1,0,9\n"
        for rows, reason in ((data, "incomplete ACK windows"),
                             (complete, "wrong transmitted rungs"),
                             (covered, "receiver decision without a frame event"),
                             ("300,B,decoded,,,,,,,,\n" + covered, "wrong covered bytes")):
            with self.subTest(reason=reason):
                for folder in (left, right):
                    (folder / "0-1001.csv").write_text(header + rows, encoding="utf-8")
                self.check_pair(left, right, reason)

    def test_match_descriptor_verdicts_by_anchor_even_when_times_tie(self):
        left, right = self.copy_pair()
        header = ("sample,station,event,turn,rx_burst,chirp_at,rung,epoch,decoded,failed,"
                  "reread,rescued,reread_attempted,reread_accepted\n")
        # An earlier detection never closes. Both decisions share a control step.
        heard = ("200,B,descriptor_lost,,,0,,,,\n200,B,descriptor,,,99,,,,\n"
                 "250,B,failed,,,99,,,,,,,0,0\n")
        settled = "250,B,settled,,1,99,4,0,0,1,0,0,,\n"
        for rows, error in (
                (heard + settled, None),
                (heard.replace("descriptor,,,99", "descriptor_lost,,,99") +
                 settled.replace(",4,0,", ",,,"), None),
                (heard + settled + settled, "unmatched descriptor anchor"),
                (heard + settled.replace(",4,0,", ",,,"), "descriptor verdict mismatch"),
                (heard + settled.replace(",99,", ",67,"), "unmatched descriptor anchor"),
                (heard.replace("failed,,,99", "failed,,,0") + settled, "last member"),
                (heard + settled.replace(",0,1,0,0", ",0,2,0,0"), "wrong member count")):
            with self.subTest(error=error):
                for folder in (left, right):
                    (folder / "0-1001.csv").write_text(header + rows, encoding="utf-8")
                self.check_pair(left, right, error)

    def check_pair(self, left, right, error=None):
        result = subprocess.run([sys.executable, "-I", "-B", CHECKER, left, right],
                                capture_output=True, text=True, timeout=10)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)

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

    def test_incomplete_call_must_charge_the_actual_timeout(self):
        left, right = self.copy_pair()
        for folder in (left, right):
            update_rows(folder / "summary.csv", timeout_samples=961)
        self.check_pair(left, right, "timeout")


if __name__ == "__main__":
    unittest.main()
