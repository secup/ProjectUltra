"""Synthetic two-item evidence, no channel or modem calls."""

import csv
from pathlib import Path
import statistics
import sys
from tempfile import TemporaryDirectory
import types
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from compare import PLAN
from compare_batch import check_call, check_stream, compare
from evidence import AIR, CAPACITY, HZ
from test_compare import save

HEADER = """seed band fading snr_db dial_hz if_filter costs limit setup fallback picked_rung first_sent_rung
bursts members elapsed timeout delivered index kind bytes encoded received confirmed""".split()
LIMIT = 30 * HZ


def stamps(seconds):
    if seconds is None:
        return -1, -1
    return (seconds - 1) * HZ, seconds * HZ


class BatchTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        base = Path(tmp.name)
        self.plan, self.root, self.out = base / "plan.csv", base / "results", base / "stats.csv"
        self.cases = [["file", 100, "wide", "good", 5, -1, "100/2900", "slowest", 30, seed] for seed in range(21, 26)]
        save(self.plan, PLAN, self.cases)
        for i in range(5):
            self.write(i, "first", 10, 20)
            self.write(i, "last", 11, 21)

    def write(self, i, arm, a, b, **changes):
        # a and b are confirmation seconds in transmission order.
        kind, size, band, fading, snr, dial, if_filter, costs, _, seed = self.cases[i]
        call = dict(seed=seed, band=band, fading=fading, snr_db=snr, dial_hz=dial, if_filter=if_filter,
                    costs=costs,
                    limit=LIMIT,
                    setup="short", fallback=0, picked_rung=4, first_sent_rung=4,
                    bursts=2, members=4, elapsed=b * HZ if b else LIMIT,
                    timeout=int(not b), delivered=int(bool(b)))
        call.update(changes)
        items = [("status", 20, 28), (kind, size, size + 28)]
        if arm == "last":
            items.reverse()
        rows = [[*call.values(), j, *item, *stamps(t)]
                for j, (item, t) in enumerate(zip(items, (a, b)))]
        folder = self.root / str(i) / arm
        folder.mkdir(parents=True, exist_ok=True)
        save(folder / "batch.csv", HEADER, rows)

    def stats(self):
        compare(self.plan, self.root, self.out)
        with self.out.open(encoding="utf-8", newline="") as source:
            return list(csv.DictReader(source))

    def rejected(self):
        with self.assertRaises((ValueError, OSError)):
            self.stats()
        self.assertFalse(self.out.exists())

    def edit(self, i, arm, which=None, **changes):
        path = self.root / str(i) / arm / "batch.csv"
        with path.open(encoding="utf-8", newline="") as source:
            rows = list(csv.DictReader(source))
        for j, row in enumerate(rows):
            if which is None or which == j:
                row.update(changes)
        save(path, HEADER, [r.values() for r in rows])

    def test_paired_clocks_charge_misses_and_goodput_counts_partial_calls(self):
        self.write(1, "first", 15, None)
        self.write(1, "last", 12, 18)
        self.write(2, "first", 11, 14, setup="fallback", fallback=1)
        self.write(2, "last", 13, None, elapsed=22 * HZ, timeout=0)
        blank = dict(setup="none", picked_rung=0, first_sent_rung=0, bursts=0, members=0)
        self.write(3, "first", None, None, **blank, elapsed=5 * HZ, timeout=0, fallback=1)
        self.write(3, "last", None, None, **blank)
        self.write(4, "first", 9, 12, setup="full")
        self.write(4, "last", None, None, first_sent_rung=0, bursts=0, members=0)
        row, = self.stats()
        self.assertEqual((row["pairs"], row["seeds"]), ("5", "21 22 23 24 25"))
        for label, counts, gains, losses, deltas in (
            ("status", ("4", "2"), "23 25", "", [-11, -3, -19, 0, -21]),
            ("file", ("3", "3"), "25", "22", [9, 18, 1, 0, -18]),
            ("batch", ("3", "2"), "23 25", "22", [-1, 12, -16, 0, -18]),
        ):
            self.assertEqual((row[label + "_delivered_first"], row[label + "_delivered_last"]),
                             counts)
            self.assertEqual((row[label + "_gain_seeds"], row[label + "_loss_seeds"]),
                             (gains, losses))
            self.assertAlmostEqual(float(row[label + "_charged_s_delta"]), statistics.mean(deltas))
            self.assertAlmostEqual(float(row[label + "_charged_s_se"]),
                                   statistics.stdev(deltas) / 5**0.5)
        self.assertAlmostEqual(float(row["status_charged_s_first"]), 75 / 5)
        self.assertEqual((row["first_data_turns"], row["last_data_turns"]), ("8", "6"))
        self.assertEqual((row["first_timeouts"], row["last_timeouts"]), ("1", "2"))
        self.assertAlmostEqual(float(row["first_bps"]), 380 * 8 / 81)
        self.assertAlmostEqual(float(row["last_bps"]), 340 * 8 / 121)
        with self.assertRaises(FileExistsError):
            self.stats()

    def test_cutoff_is_inclusive_and_card_lookahead_does_not_earn_credit(self):
        self.write(0, "first", 10, 30)
        self.write(1, "first", 10, None)
        self.edit(1, "first", 1, received=LIMIT, confirmed=LIMIT + 1)
        self.write(2, "first", 10, None)
        self.edit(2, "first", 1, received=LIMIT + 1, confirmed=LIMIT + 2)
        self.write(3, "first", 10, None)
        self.edit(3, "first", 1, received=LIMIT - 1)  # lost ACK
        self.write(4, "first", 10, 10)  # one burst can release both items
        row, = self.stats()
        self.assertEqual(row["status_delivered_first"], "5")
        self.assertEqual(row["file_delivered_first"], "2")
        self.assertEqual(row["batch_loss_seeds"], "22 23 24")
        self.assertEqual(float(row["file_charged_s_first"]), 26)

    def test_compressible_logs_share_seeds_with_files_in_distinct_cells(self):
        self.cases.extend([["log", *row[1:]] for row in self.cases])
        save(self.plan, PLAN, self.cases)
        for i in range(5, 10):
            for arm, index in (("first", 1), ("last", 0)):
                self.write(i, arm, 8, 9, picked_rung=5, bursts=1, members=1)
                self.edit(i, arm, index, encoded=90)
        file, log = self.stats()
        self.assertEqual((file["kind"], log["kind"]), ("file", "log"))
        self.assertEqual(float(log["last_bps"]), 120 * 8 / 9)
        self.assertEqual(float(log["batch_charged_s_se"]), 0)

    def test_all_failed_dials_count_even_with_no_completed_turn(self):
        for i in range(5):
            for arm in ("first", "last"):
                self.write(i, arm, None, None, setup="none", picked_rung=0,
                           first_sent_rung=0, bursts=0, members=0)
        row, = self.stats()
        self.assertEqual(row["first_opening_raw_bps"], "")
        self.assertEqual(float(row["last_bps"]), 0)
        self.assertEqual(row["status_charged_s_pairs"], "5")
        self.assertEqual(float(row["file_charged_s_last"]), 30)
        self.assertEqual(float(row["batch_charged_s_delta"]), 0)

    def test_queue_must_fit_including_the_short_caller_identity(self):
        for i, case in enumerate(self.cases):
            case[1] = 2**24 - 56  # the status and sample.bin overhead fill the stream
            for arm in ("first", "last"):
                self.write(i, arm, None, None, setup="full", first_sent_rung=0,
                           bursts=0, members=0)
        save(self.plan, PLAN, self.cases)
        self.edit(4, "last", setup="short")
        self.rejected()
        self.edit(4, "last", setup="full")
        self.assertEqual(self.stats()[0]["first_data_turns"], "0")

    def test_conflicting_arms_or_items_fail_closed(self):
        for index, changes in (
            (0, dict(seed=24)), (1, dict(elapsed=1)), (0, dict(index=1)),
            (0, dict(kind="file")), (1, dict(kind="log")), (0, dict(bytes=19)),
            (1, dict(bytes=20)), (0, dict(encoded=46)), (1, dict(encoded=32)),
            (1, dict(encoded=127)),  # plausible length but different from its mate
            (1, dict(received=-1)), (1, dict(confirmed=-2)), (0, dict(confirmed=8 * HZ)),
            (0, dict(confirmed=-1)), (1, dict(received=8 * HZ)),
            (1, dict(received=LIMIT + 1)), (1, dict(confirmed=LIMIT + 1)),
        ):
            with self.subTest(index=index, changes=changes):
                self.write(4, "first", 10, 20)
                self.edit(4, "first", index, **changes)
                self.rejected()

    def test_call_must_back_both_items_and_the_plan(self):
        for change in (
            dict(seed=21), dict(costs="free"), dict(band="narrow"), dict(fading="poor"), dict(dial_hz=1), dict(if_filter="none"), dict(snr_db="nan"),
            dict(limit=LIMIT + 1), dict(elapsed=22 * HZ), dict(timeout=1), dict(delivered=0),
            dict(fallback=1), dict(setup="fallback"), dict(picked_rung=14),
            dict(first_sent_rung=0), dict(first_sent_rung=14), dict(bursts=0),
            dict(members=1), dict(members=33), dict(bursts=1, members=1),
            dict(setup="none", picked_rung=0, first_sent_rung=0, bursts=0, members=0),
            dict(confirmed="09"), dict(setup="burst-short", bursts=1),
        ):
            with self.subTest(change=change):
                self.write(4, "last", 11, 21)
                self.edit(4, "last", **change)
                self.rejected()

    def test_the_opening_burst_holds_its_rungs_window(self):
        # 66 encoded bytes and no caller identity. One narrow R1 frame carries 50, two R2 frames
        # 100. Later bursts hold two members and at most 1448 bytes each.
        band = AIR["narrow"]
        case = types.SimpleNamespace(band="narrow", air=band, seed=1, fading="good", snr_db=5.0,
                                     dial_hz=0.0, if_filter="none", costs="slowest", limit=LIMIT)

        def check(rung, turns, members, sizes=(28, 38), setup="full", seconds=28):
            row = dict(seed=1, band="narrow", fading="good", snr_db="5", dial_hz="0",
                       if_filter="none", costs="slowest", limit=LIMIT, setup=setup, fallback=0,
                       picked_rung=4, first_sent_rung=rung, bursts=turns, members=members,
                       elapsed=seconds * HZ, timeout=0)
            check_call(row, case)
            check_stream([dict(row, encoded=n) for n in sizes], (1, 1), case)

        check(2, 1, 2)
        check(1, 2, 3)
        for bad in ((1, 1, 2), (1, 2, 4), (2, 1, 3), (3, 1, 1)):
            with self.subTest(bad=bad), self.assertRaisesRegex(ValueError, "DATA"):
                check(*bad)
        # Of four members in two turns at least two are the opening's, at R2 with 50 bytes each.
        top = 2 * max(CAPACITY)
        check(2, 2, 4, (28, 72 + top), seconds=29)
        with self.assertRaisesRegex(ValueError, "capacity"):
            check(2, 2, 4, (28, 73 + top), seconds=29)

    def test_frame_4_after_a_first_burst_needs_another_burst(self):
        self.edit(4, "last", setup="burst-short")
        self.stats()

    def test_nothing_is_confirmed_without_setup(self):
        # First bursts nobody answered: DATA went out and may have arrived, unconfirmed.
        sent = dict(setup="none", picked_rung=0)
        self.write(4, "last", 11, 21)
        self.edit(4, "last", **sent)
        self.rejected()
        self.write(4, "last", None, None, **sent)
        self.edit(4, "last", which=0, received=11 * HZ)
        self.assertEqual(self.stats()[0]["pairs"], "5")

    def test_plan_must_be_complete_and_have_distinct_file_seeds(self):
        for cases in (self.cases[:4], self.cases[:-1] + self.cases[:1],
                      [["status", *row[1:]] for row in self.cases],
                      [self.cases[0][:-1] + [54201], *self.cases[1:]]):
            save(self.plan, PLAN, cases)
            self.rejected()

    def test_unexpected_or_missing_results_and_truncated_records(self):
        row = self.root / "4"
        arm = row / "last"
        for path in (self.root / "5", row / "extra", arm / "batch.partial"):
            path.mkdir()
            self.rejected()
            path.rmdir()
        path = arm / "batch.csv"
        lines = path.read_text(encoding="utf-8").splitlines()
        for contents in (lines[:2], [*lines, lines[1]], [lines[0] + " ", *lines[1:]],
                         [*lines[:2], lines[2] + ","]):
            path.write_text("\n".join(contents), encoding="utf-8")
            self.rejected()
        path.unlink()
        self.rejected()
        arm.rmdir()
        self.rejected()


if __name__ == "__main__":
    unittest.main()
