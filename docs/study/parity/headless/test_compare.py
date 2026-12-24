"""Synthetic cohorts. No modem calls or channel realizations."""

import csv
from pathlib import Path
import statistics
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import compare
from evidence import HZ, SETUP
from test_evidence import HEADER, ROW, example
from test_v1_evidence import files, frame, level

TICKS = 10  # one test interval per tenth of a second
TIMEOUT = 30


def save(path, header, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


class CompareTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        p = Path(tmp.name)
        self.root, self.plan, self.out = p / "results", p / "plan.csv", p / "stats.csv"
        self.cases = [["file", 100, "wide", "good", 5, 0, "none", "slowest", TIMEOUT, i] for i in range(21, 26)]
        save(self.plan, compare.PLAN, self.cases)

    def pair(self, index, before, after, *, setup=None):
        # A positive value is the later verdict stamp. A missing value uses
        # the entire limit. A negative value is an early terminal failure.
        kind, *_, seed = self.cases[index]
        for gen, stamp in (("v1", before), ("v2", after)):
            d = self.root / str(index) / gen
            d.mkdir(parents=True)
            r = dict(ROW, seed=seed, generation=gen, limit=TIMEOUT * HZ, kind=kind,
                     costs=self.cases[index][7] if gen == "v2" else "none")
            for field in ("caller_up", "peer_up", "confirmed"):
                r[field] = int(r[field]) * (HZ // TICKS)
            if stamp is not None:
                stamp *= HZ // TICKS
            if stamp is not None and stamp > 0:
                r.update(elapsed=stamp, received=stamp)
                if gen == "v2":
                    r.update(received=stamp - HZ, confirmed=stamp)
            else:
                r.update(received=-1, confirmed=-1, confirmations=0, receipts=0,
                         matches=0, delivered=0, timeout=int(stamp is None),
                         elapsed=HZ * TIMEOUT if stamp is None else -stamp,
                         caller_failed=-1 if stamp is None else -stamp,
                         peer_failed=-1 if stamp is None else -stamp)
            save(d / "call.csv", HEADER, [r.values()])
            if gen == "v2":
                record = dict(example() if setup is None else setup, seed=seed, kind=kind)
                save(d / "v2.csv", SETUP, [record.values()])
            else:
                files(d, [level(queued=120000)],
                      [frame(queued=120000, frame_start=121000, frame_end=271000)])

    def stats(self):
        compare.compare(self.plan, self.root, self.out)
        with self.out.open(newline="", encoding="utf-8") as stream:
            return list(csv.DictReader(stream))

    def two_builds(self, base, candidate, *, changed=None, setup=None):
        current = self.root
        self.root = current.with_name("second")
        for i, t in enumerate(candidate):
            self.pair(i, 150, t, setup=setup if i == changed else None)
        self.second = self.root
        self.root = current
        for i, t in enumerate(base):
            self.pair(i, 150, t)

    def builds(self):
        compare.compare_builds(self.plan, self.root, self.second, self.out)
        with self.out.open(newline="", encoding="utf-8") as stream:
            return list(csv.DictReader(stream))

    def test_change_of_build_keeps_losses_and_the_paired_clock(self):
        # Same negotiated R5 in both builds. Only one first transmission changes.
        first = dict(example(), first_sent_rung="4", bursts_r3="0", members_r3="0",
                     raw_bps_r3="", bursts_r4="1", members_r4="1",
                     raw_bps_r4=str(59 * 0.5 * HZ / 1152), capacity_bytes="152")
        self.two_builds([100, 120, 140, None, 200], [200, -180, 180, 150, 200],
                        changed=2, setup=first)
        row, = self.builds()
        self.assertEqual((row["loss_seeds"], row["gain_seeds"]), ("22", "24"))
        self.assertEqual((row["base_failed"], row["candidate_failed"]), ("1", "1"))
        self.assertEqual((row["base_timeout"], row["candidate_timeout"]), ("1", "0"))
        changes = [10, 18, 4, -15, 0]
        self.assertAlmostEqual(float(row["charged_s_delta"]), statistics.mean(changes))
        self.assertAlmostEqual(float(row["charged_s_se"]), statistics.stdev(changes) / 5**0.5)
        self.assertEqual(row["joint_elapsed_s_pairs"], "3")
        self.assertAlmostEqual(float(row["joint_elapsed_s_delta"]), 14 / 3)
        self.assertAlmostEqual(float(row["base_bps"]), 3200 / 86)
        self.assertAlmostEqual(float(row["candidate_bps"]), 3200 / 91)
        self.assertEqual((row["base_members"], row["candidate_members"]), ("15", "13"))
        self.assertEqual(row["first_changes"], "23=3>4")
        self.assertEqual((row["base_first_robust"], row["candidate_first_ofdm"]), ("5", "1"))
        with self.assertRaises(FileExistsError):
            self.builds()

    def test_changed_control_bytes_reject_the_entire_comparison(self):
        self.two_builds([120] * 5, [120] * 5)
        for filename in ("call.csv", "v1_data.csv", "levels.csv"):
            with self.subTest(filename=filename):
                # Different line endings are still valid CSV. The v1 records must be identical.
                p = self.second / "4" / "v1" / filename
                original = p.read_bytes()
                p.write_bytes(original.replace(b"\r\n", b"\n") if b"\r\n" in original
                              else original.replace(b"\n", b"\r\n"))
                with self.assertRaisesRegex(ValueError, "v1 control"):
                    self.builds()
                self.assertFalse(self.out.exists())
                p.write_bytes(original)

    def test_all_failed_calls_keep_the_deadline_and_have_no_joint_time(self):
        self.two_builds([None] * 5, [-180] * 5)
        row, = self.builds()
        self.assertEqual((row["charged_s_pairs"], row["joint_elapsed_s_pairs"]), ("5", "0"))
        self.assertEqual(float(row["charged_s_delta"]), 0)
        self.assertEqual(row["joint_elapsed_s_delta"], "")
        self.assertEqual(row["first_changes"], "")
        self.assertEqual(float(row["base_seconds"]), 150)
        self.assertEqual(float(row["candidate_seconds"]), 90)

    def test_missing_first_burst_is_a_loss_without_a_waveform(self):
        blank = dict(example(), first_sent_rung="0", bursts_r3="0", members_r3="0",
                     raw_bps_r3="", capacity_bytes="0")
        self.two_builds([120] * 5, [120] * 4 + [None], changed=4, setup=blank)
        row, = self.builds()
        self.assertEqual(row["first_changes"], "25=3>0")
        self.assertEqual(row["loss_seeds"], "25")
        self.assertEqual(row["candidate_first_robust"], "4")
        self.assertEqual(row["candidate_first_ofdm"], "0")
        self.assertEqual(row["candidate_picked_ofdm"], "5")

    def test_reusing_one_result_tree_is_not_a_build_comparison(self):
        self.two_builds([120] * 5, [120] * 5)
        with self.assertRaises(ValueError):
            compare.compare_builds(self.plan, self.root, self.root, self.out)
        self.assertFalse(self.out.exists())

    def test_each_build_must_match_the_manifest(self):
        self.two_builds([120] * 5, [120] * 5)
        for root in (self.root, self.second):
            extra = root / "repeat"
            extra.mkdir()
            with self.assertRaises(ValueError):
                self.builds()
            self.assertFalse(self.out.exists())
            extra.rmdir()
        path = self.second / "4" / "v2" / "call.csv"
        path.write_text(path.read_text(encoding="utf-8").replace(",25,", ",21,", 1),
                        encoding="utf-8")
        with self.assertRaises(ValueError):
            self.builds()
        self.assertFalse(self.out.exists())

    def test_paired_airtime_includes_timeout_and_early_failure(self):
        a = [100, 120, 140, None, 200]
        b = [200, -180, 180, 150, 200]
        for i, (x, y) in enumerate(zip(a, b)):
            self.pair(i, x, y)
        row, = self.stats()

        def rate(times):
            ticks = sum(abs(t or TIMEOUT * TICKS) for t in times)
            return 800 * TICKS * sum(1 for t in times if t and t > 0) / ticks

        leaves = [rate(b[:i] + b[i+1:]) - rate(a[:i] + a[i+1:]) for i in range(5)]
        self.assertAlmostEqual(float(row["bps_delta"]), rate(b) - rate(a))
        self.assertAlmostEqual(float(row["bps_se"]), 2 * statistics.pstdev(leaves))
        self.assertEqual((row["loss_seeds"], row["gain_seeds"]), ("22", "24"))
        self.assertEqual((row["v1_timeout"], row["v2_timeout"]), ("1", "0"))
        self.assertEqual((row["v1_failed"], row["v2_failed"]), ("1", "1"))
        self.assertEqual((row["connect_s_pairs"], row["transfer_s_pairs"]), ("5", "3"))
        self.assertAlmostEqual(float(row["joint_elapsed_s_delta"]), 140 / (3 * TICKS))
        # Charge both failures the full deadline, even the early failure at 18s.
        self.assertEqual(row["charged_s_pairs"], "5")
        self.assertEqual(float(row["charged_s_v1"]), (10 + 12 + 14 + 30 + 20) / 5)
        self.assertEqual(float(row["charged_s_v2"]), (20 + 30 + 18 + 15 + 20) / 5)
        self.assertAlmostEqual(float(row["charged_s_delta"]), (10 + 18 + 4 - 15) / 5)
        self.assertEqual((row["v2_first_robust"], row["v2_first_ofdm"]), ("5", "0"))
        self.assertEqual((row["v2_compressed"], row["v2_saved_bytes"]), ("0", "0"))
        self.assertEqual((row["v2_picked_robust"], row["v2_picked_ofdm"]), ("0", "5"))
        self.assertEqual(row["v2_changed_first"], "5")
        self.assertEqual(row["v2_members"], "15")
        self.assertEqual(row["v1_members"], "5")
        self.assertEqual(row["v1_capacity_bytes"], "1560")
        self.assertIn("OFDM-CHIRP/QPSK/R1/2/8cw=", row["v1_raw_bps"])
        self.assertEqual(row["v2_capacity_bytes"], "750")
        self.assertEqual(row["v2_delivered_stream_bytes"], "584")
        self.assertTrue(row["v2_raw_bps"].startswith("R3="))
        # Joint v1 confirmations at 8 s, v2 at 20, 18 and 20 s. Setup times match.
        self.assertAlmostEqual(float(row["transfer_s_delta"]), (20 + 18 + 20) / 3 - 8)
        self.assertEqual(row["v2_data_turns"], "10")
        with self.assertRaises(FileExistsError):
            self.stats()

    def test_profiles_keep_compression_and_first_turns_separate(self):
        self.cases = [[kind, 100, "wide", "good", 5, 0, "none", "slowest", TIMEOUT, seed]
                      for kind in ("status", "log") for seed in range(21, 26)]
        save(self.plan, compare.PLAN, self.cases)
        for i in range(5):
            # 100 raw status bytes on a short call. R4 picked and used.
            status = dict(example(), stream_bytes="126", picked_rung="4", first_sent_rung="4",
                          bursts_r3="0", members_r3="0", raw_bps_r3="", bursts_r4="1",
                          members_r4="1", raw_bps_r4=str(59 * 0.5 * HZ / 1152),
                          capacity_bytes="152")
            self.pair(i, 150, 120, setup=status)
            # 80 encoded bytes after fallback, file metadata but no short identity.
            log = dict(example(), setup="fallback", fallback="1", stream_bytes="108")
            self.pair(i + 5, 150, 200, setup=log)
        status, log = self.stats()
        self.assertEqual((status["kind"], log["kind"]), ("status", "log"))
        self.assertEqual((status["v2_saved_bytes"], log["v2_saved_bytes"]), ("0", "100"))
        self.assertEqual((status["v2_compressed"], log["v2_compressed"]), ("0", "5"))
        self.assertEqual((status["v2_first_ofdm"], log["v2_first_ofdm"]), ("5", "0"))
        self.assertEqual((status["v2_changed_first"], log["v2_changed_first"]), ("0", "5"))

    def test_no_joint_delivery(self):
        for i in range(5):
            self.pair(i, None, None)
        row, = self.stats()
        self.assertEqual(float(row["bps_delta"]), 0)
        self.assertEqual(row["transfer_bps_pairs"], "0")
        self.assertEqual(row["transfer_bps_delta"], "")
        self.assertEqual(row["joint_elapsed_s_se"], "")
        self.assertEqual(float(row["charged_s_v1"]), TIMEOUT)
        self.assertEqual(float(row["charged_s_delta"]), 0)

    def test_full_recovery_is_not_a_speed_pair(self):
        for i in range(5):
            self.pair(i, None, 100)
        row, = self.stats()
        self.assertEqual(float(row["delivered_delta"]), 1)
        self.assertEqual(float(row["bps_delta"]), 800 * TICKS / 100)
        self.assertEqual(row["gain_seeds"], "21 22 23 24 25")
        self.assertEqual(row["joint_elapsed_s_v2"], "")
        self.assertEqual(row["transfer_s_pairs"], "0")
        self.assertEqual(float(row["connect_s_v1"]), 20 / TICKS)

    def test_only_one_joint_delivery_has_no_error_estimate(self):
        for i in range(5):
            self.pair(i, 100, 120 if i == 0 else None)
        row, = self.stats()
        self.assertEqual(row["joint_elapsed_s_pairs"], "1")
        self.assertEqual(row["joint_elapsed_s_se"], "")
        self.assertAlmostEqual(float(row["joint_elapsed_s_delta"]), 20 / TICKS)
        self.assertEqual(row["loss_seeds"], "22 23 24 25")

    def test_duplicate_and_short_cells(self):
        for rows in ([], self.cases[:4], self.cases + [self.cases[0]],
                     self.cases + [["file", 100, "wide", "good", "5.0", -0., "none", "slowest", TIMEOUT,
                                    21]]):
            save(self.plan, compare.PLAN, rows)
            with self.assertRaises(ValueError):
                compare.plan(self.plan)

    def test_reuse_across_different_cells_does_not_pool_them(self):
        for at, other in ((2, "narrow"), (4, 10), (6, "100/2900"), (7, "free")):
            rows = [r for case in self.cases for r in (case, case[:at] + [other] + case[at + 1:])]
            save(self.plan, compare.PLAN, rows)
            first, second = compare.plan(self.plan).values()
            self.assertEqual(first[25][0], 8)
            self.assertEqual(second[25][0], 9)

    def test_no_output_if_last_pair_is_wrong(self):
        for i in range(4):
            self.pair(i, 100, 100)
        with self.assertRaises(ValueError):
            self.stats()
        self.cases[-1][-1] = 99
        self.pair(4, 100, 100)
        with self.assertRaises(ValueError):
            self.stats()
        self.assertFalse(self.out.exists())

    def test_extra_observation(self):
        for i in range(5):
            self.pair(i, 100, 100)
        (self.root / "4" / "repeat").mkdir()
        with self.assertRaises(ValueError):
            self.stats()
        self.assertFalse(self.out.exists())


if __name__ == "__main__":
    unittest.main()
