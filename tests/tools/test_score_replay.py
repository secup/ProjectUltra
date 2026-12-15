"""Adversarial schedules for the burst replay scorer."""

import csv
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from score_replay import FIELDS, RUNGS, report


def fixture(rung, burst, slot):
    # Rung 4 predicts all targets poorly. The other sources disagree with it.
    return dict(seed=1071, channel="poor/qsb-3-60", snr_db=6, dial_hz=7.3, bursts=3,
                turn_samples=48000, burst=burst, air_start=48000 * burst, stream_digest=burst + 1,
                rung=rung,
                slots=2, payload_bytes=10 * rung, anchor=1, descriptor=1, read_rung=rung,
                slot=slot, reported=1, accepted=1, service=1, reread_attempted=0,
                reread_accepted=0, valid=1, censored_cells=0,
                **{f"i{r}": 0.4 for r in RUNGS},
                **{f"p{r}": (0.25 if rung == 4 else 0.9) for r in RUNGS})


def unavailable(row):
    row.update(valid=0, **{f"p{r}": "" for r in RUNGS})


def erase(row):
    unavailable(row)
    row.update(**{f"i{r}": "" for r in RUNGS})


def logit(p):
    if p == "":
        return ""
    if p in (0, 1):
        return 1000 if p else -1000  # exercise both tails beyond exp's range
    return math.log(p / (1 - p)) if 0 < p < 1 else "nan"


def save(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, FIELDS)
        writer.writeheader()
        for row in rows:
            values = {f"z{r}": logit(row[f"p{r}"]) for r in RUNGS}
            writer.writerow({**values, **row})
    return path


class Scoring(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.out = self.root / "scores"
        self.data = {(r, b, i): fixture(r, b, i)
                     for r in RUNGS for b in range(3) for i in range(2)}

    def score(self):
        report([save(self.root / "data.csv", reversed(list(self.data.values())))], self.out)

    def rows(self, name, **match):
        with (self.out / (name + ".csv")).open(encoding="utf-8", newline="") as stream:
            return [row for row in csv.DictReader(stream)
                    if all(row[k] == str(v) for k, v in match.items())]

    def test_disjoint_prediction_and_future_outcome(self):
        # A fallback decoded target DATA. Its lost descriptor still costs both slots.
        for i in range(2):
            target = self.data[5, 1, i]
            unavailable(target)
            target.update(descriptor=0, service=0)
        self.score()
        a, b, c = self.rows("windows", source=4, target=5)
        self.assertEqual(float(a["expected_target_Bps"]), 25)
        self.assertEqual(float(a["expected_source_Bps"]), 20)
        self.assertEqual(float(a["next_delta_Bps"]), -80)
        self.assertEqual(float(b["next_delta_Bps"]), 20)
        self.assertEqual(c["next_delta_Bps"], "")
        lost, = self.rows("acquisition", rung=5)
        self.assertEqual((lost["lost_anchor"], lost["lost_descriptor"]), ("0", "1"))
        self.assertEqual((lost["accepted"], lost["service"]), ("6", "4"))
        _, absent, later = self.rows("windows", source=5, target=4)
        self.assertEqual(absent["expected_target_Bps"], "")
        self.assertEqual(later["n"], "2")
        scored, = self.rows("calibration", source=4, target=5)
        self.assertEqual((scored["scored"], scored["successes"]), ("6", "4"))
        self.assertAlmostEqual(float(scored["brier"]), (4 * .75**2 + 2 * .25**2) / 6)

    def test_missing_and_erased_information_are_different(self):
        erase(self.data[4, 0, 0])  # reported without a usable reading, no vote
        for i in range(2):
            erase(self.data[4, 1, i])
        slot = self.data[4, 2, 0]
        erase(slot)
        slot.update(reported=0, accepted=0, service=0, read_rung="")
        self.data[4, 2, 1].update(reread_attempted=1, reread_accepted=1, i4=0, p4=0)
        self.score()
        a, b, c = self.rows("windows", source=4, target=5)
        self.assertEqual([x["n"] for x in (a, b, c)], ["1", "1", "2"])
        self.assertEqual([x["eligible"] for x in (a, b, c)], ["1", "0", "1"])
        self.assertEqual(float(c["expected_target_Bps"]), 18.75)
        scored, = self.rows("calibration", source=4, target=4)
        self.assertEqual((scored["scored"], scored["unavailable"]), ("2", "4"))
        self.assertEqual(float(scored["mean_p"]), 0.125)

    def test_predictions_alone_do_not_authorize_a_climb(self):
        for i in range(2):
            self.data[5, 0, i].update(accepted=0, service=0, p6=1, p5=0)
        self.score()
        first = self.rows("windows", source=5, target=6)[0]
        self.assertEqual(float(first["expected_target_Bps"]), 120)
        self.assertEqual(first["eligible"], "0")

    def test_lost_anchor_keeps_both_the_mean_and_window_count(self):
        for i in range(2):
            for b in (0, 2):
                self.data[4, b, i].update(p5=.5)
            missing = self.data[4, 1, i]
            erase(missing)
            missing.update(anchor=0, descriptor=0, reported=0, read_rung="", accepted=0, service=0)
        self.score()
        before, missing, after = self.rows("windows", source=4, target=5)
        self.assertEqual([r["n"] for r in (before, missing, after)], ["1", "1", "2"])
        self.assertEqual(float(after["expected_target_Bps"]), 50)

    def test_no_anchor_no_vote_and_zero_target_service(self):
        for i in range(2):
            row = self.data[5, 1, i]
            erase(row)
            row.update(anchor=0, descriptor=0, read_rung="", reported=0, accepted=0, service=0)
        self.score()
        summary, = self.rows("acquisition", rung=5)
        self.assertEqual((summary["lost_anchor"], summary["lost_descriptor"]), ("1", "0"))
        self.assertEqual(self.rows("windows", source=4, target=5)[0]["next_delta_Bps"], "-80.0")

    def test_exact_bins_wilson_and_correct_certain_predictions(self):
        for i, p in enumerate((0, .1, .3, .7, .9, 1)):
            self.data[4, i // 2, i % 2]["p5"] = p
        self.data[5, 0, 0].update(accepted=0, service=0)
        self.score()
        rows = self.rows("reliability", source=4, target=5)
        self.assertEqual([int(row["scored"]) for row in rows], [1, 1, 1, 1, 2])
        self.assertEqual(float(rows[0]["low95"]), 0)
        self.assertAlmostEqual(float(rows[0]["high95"]), 0.793450686, places=7)
        self.assertAlmostEqual(float(rows[-1]["low95"]), 0.342380228, places=7)
        self.assertEqual(float(rows[-1]["high95"]), 1)
        summary, = self.rows("calibration", source=4, target=5)
        self.assertEqual((summary["geometry"], summary["split"]), ("wide", "smoke"))
        self.assertAlmostEqual(float(summary["log_loss"]), -math.log(.1 * .3 * .7 * .9) / 6)
        self.assertEqual((summary["confident_misses"], summary["surprise_decodes"]), ("0", "0"))

    def test_rounded_probabilities_keep_exact_tail_losses(self):
        self.data[4, 0, 0].update(p5=0, p6=1)
        self.data[6, 0, 0].update(accepted=0, service=0)
        self.score()
        for r, field in ((5, "surprise_decodes"), (6, "confident_misses")):
            summary, = self.rows("calibration", source=4, target=r)
            self.assertEqual(summary[field], "1")
            self.assertEqual(float(summary[field + "_loss"]), 1000)
            self.assertAlmostEqual(float(summary["log_loss"]), (1000 - 5 * math.log(.25)) / 6)
        tails = self.rows("confident_errors")
        self.assertEqual(len(tails), 2)
        self.assertTrue(all(float(row["loss"]) == 1000 for row in tails))

    def test_strict_confidence_threshold_and_ordinary_rounded_miss(self):
        self.data[4, 0, 0].update(p5=1, z5=41.0, p6=.99, z6=math.log(99))
        for r in (5, 6):
            self.data[r, 0, 0].update(accepted=0, service=0)
        self.score()
        miss, = self.rows("confident_errors")
        self.assertEqual((miss["target"], miss["service"]), ("5", "0"))
        self.assertEqual(float(miss["loss"]), 41)

    def test_no_valid_scores_are_blank(self):
        for row in self.data.values():
            erase(row)
        self.score()
        summary, = self.rows("calibration", source=4, target=5)
        self.assertEqual((summary["scored"], summary["unavailable"]), ("0", "6"))
        self.assertEqual(summary["log_loss"], "")
        for row in self.rows("reliability"):
            self.assertEqual((row["scored"], row["low95"], row["high95"]), ("0", "", ""))

    def test_only_the_last_four_contributing_bursts_count(self):
        self.data = {(r, b, i): dict(fixture(r, b, i), bursts=6, p5=(b + 1) / 10)
                     for r in RUNGS for b in range(6) for i in range(2)}
        for i in range(2):
            erase(self.data[4, 3, i])
        self.score()
        rows = self.rows("windows", source=4, target=5)
        self.assertEqual([r["n"] for r in rows], list("123344"))
        self.assertAlmostEqual(float(rows[-1]["expected_target_Bps"]), 40)

    def test_reject_corruption_before_publication(self):
        row = self.data[5, 0, 0]
        changes = (dict(anchor=0), dict(service=0), dict(air_start=1), dict(payload_bytes=2),
                   dict(p5=math.nan), dict(p4=1.5), dict(z4=3), dict(z5=math.inf),
                   dict(z4=logit(.9) + 1e-5),
                   dict(accepted=0, service=0, reread_attempted=1, reread_accepted=1),
                   dict(z5=""), dict(read_rung=4), dict(reported=0),
                   dict(stream_digest=2), dict(stream_digest=2**64), dict(stream_digest=-1),
                   dict(descriptor=0), dict(seed=1002), dict(channel="bad"), dict(slot=1))
        for index, change in enumerate(changes):
            with self.subTest(change=change):
                self.out = self.root / f"bad-{index}"
                self.data[5, 0, 0] = dict(row, **change)
                with self.assertRaises(ValueError):
                    self.score()
                self.assertFalse(self.out.exists())

    def test_reported_fallback_cannot_predict(self):
        for i in range(2):
            self.data[4, 1, i].update(descriptor=0, service=0)
        with self.assertRaisesRegex(ValueError, "verdicts"):
            self.score()
        self.assertFalse(self.out.exists())

    def test_different_stream_in_one_worker(self):
        for row in self.data.values():
            if row["rung"] == 13 and row["burst"] == 2:
                row.update(stream_digest=42)
        with self.assertRaisesRegex(ValueError, "stream"):
            self.score()
        self.assertFalse(self.out.exists())

    def test_incomplete_grid_and_split_workers(self):
        workers = [save(self.root / f"{r}.csv", [row for row in self.data.values()
                                                if row["rung"] == r]) for r in RUNGS]
        for files in (workers[:-1], workers + workers[:1]):
            with self.assertRaises(ValueError):
                report(files, self.out)
            self.assertFalse(self.out.exists())
        report(workers, self.out)
        self.assertEqual(len(self.rows("windows")), 300)

    def test_forbid_reserved_seed_even_on_complete_grid(self):
        for seed in (54201, 55400):
            for row in self.data.values():
                row.update(seed=seed)
            with self.subTest(seed=seed), self.assertRaises(ValueError):
                self.score()


if __name__ == "__main__":
    unittest.main()
