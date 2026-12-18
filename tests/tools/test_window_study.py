"""Synthetic paired window sweeps. No station or simulation is launched."""

import math
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_paired_calls import audited, read, write  # noqa: E402
import window_study as study  # noqa: E402


# Generate the plan independently. Every call lasts 1000 s, so measuring the
# whole call instead of its transfer would give the windows identical speeds.
SEEDS = range(79501, 79565)
SAMPLE = ("good", 10, 16384)


def call(cell, seed, window, gain):
    sent = gain is not None
    pick = 4 if window == 13 else 5
    speed = 1024 * math.exp(gain) if sent else 0
    size = cell["file_bytes"] if sent else 0
    return dict(cell=0, arm="commands", policy="provisional", geometry="wide",
                snr_db=cell["snr_db"], snr_ba_db=cell["snr_db"], direction="ab",
                level_ab="none", level_ba="none", level_trace="none", seed=seed,
                elapsed_s=1000, connect_s=1 if sent else "", delivered_bytes=size,
                transfer_s=8 * size / speed if sent else "", picked_rung=pick if sent else "",
                first_sent_rung=pick if sent else "", sent_rungs=f"{pick}=1" if sent else "")


def sweep(folder, key, window, gain):
    channel, snr, size = key
    folder.mkdir()
    summary = dict(channel=channel, file_bytes=size, arm="commands", policy="provisional",
                   geometry="wide", trace="station_only", direction="ab", initial_rung="auto",
                   peak=0.5, clock_ppm=0, dial_hz=0, keying="ptt", timeout_samples=86400000,
                   occupied_hz=2765.625, raw_bps="", shannon_bps=10000, snr_db=snr,
                   snr_ba_db=snr, level_ab="none", level_ba="none", ofdm_window=window,
                   first_seed=SEEDS.start, seeds=len(SEEDS))
    logs = [call(summary, seed, window, gain(key, seed)) for seed in SEEDS]
    delivered = [row for row in logs if row["delivered_bytes"]]
    bits = 8 * size * len(delivered)
    transfer = sum(row["transfer_s"] for row in delivered)
    failed = len(logs) - len(delivered)
    summary.update(pooled_bps=bits / (1000 * len(logs)), failed_s=failed * 1000,
                   failures=failed, transfer_bps=bits / transfer if delivered else "")
    write(folder / "summary.csv", [summary])
    write(folder / "calls.csv", logs if window == 13 else logs[::-1])
    audited(folder)


def varied(key, seed):
    return 0.1 + (0.02 if seed % 2 else -0.02)


def build(folder, window, gain):
    folder.mkdir()
    for channel in ("awgn", "good", "moderate", "poor"):
        for snr in ([15] if channel == "poor" else [10, 20]):
            for size in [16384, 65536]:
                sweep(folder / f"{channel}-{snr}-{size}", (channel, snr, size), window, gain)


class Statistics(unittest.TestCase):
    def test_quantiles_are_one_sided_with_two_registered_comparisons(self):
        self.assertAlmostEqual(study.critical(1), 1 / math.tan(math.pi * 0.025), places=11)
        # Integrating the density for two degrees of freedom gives this inverse.
        self.assertAlmostEqual(study.critical(2), 0.95 * math.sqrt(2 / (1 - 0.95 ** 2)), places=11)
        self.assertAlmostEqual(study.critical(63), 1.998341, places=6)

    def test_jackknife_keeps_cell_weights_when_overlaps_differ(self):
        # Three shared seeds and a fourth only in B. Deleting an absent
        # seed leaves both cells unchanged. Empty seeds still enter the SE.
        a = dict(zip(SEEDS, [0, 1, 2]))
        b = dict(zip(SEEDS, [1, 1, 2, 4]))
        result = study.overall([a, b])
        self.assertAlmostEqual(result.mean, 1.5)
        deletes = [(1.5 + 7 / 3) / 2, (1 + 7 / 3) / 2, (0.5 + 2) / 2, (1 + 4 / 3) / 2]
        deletes.extend([1.5] * 60)
        expected = math.sqrt(63 / 64 * sum((x - sum(deletes) / 64) ** 2 for x in deletes))
        self.assertAlmostEqual(result.se, expected)
        self.assertEqual(result.df, 63)

    def test_sparse_and_constant_samples_cannot_qualify(self):
        for n in range(3):
            result, reason = study.assess([dict(zip(SEEDS, range(n)))], True, 0)
            self.assertIsNone(result.lower)
            self.assertEqual(reason, "insufficient pairs")
        self.assertIsNone(study.cell_limit([1, 1, 1]).lower)
        grid = [dict.fromkeys(SEEDS, 1)]
        self.assertEqual(study.assess(grid, True, 0)[1], "zero jackknife variance")

    def test_overall_gain_has_to_clear_zero(self):
        # The mean here is positive, its lower bound negative but above the cell floor.
        grid = [{s: 0.001 + (0.02 if s % 2 else -0.02) for s in SEEDS}]
        result, reason = study.assess(grid, True, 0)
        self.assertGreater(result.lower, -0.03)
        self.assertLess(result.lower, 0)
        self.assertEqual(reason, "overall bound")


class WindowStudy(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.ref, self.eight, self.four, self.out = [Path(temp.name) / name
                                                    for name in ("w13", "w8", "w4", "result")]
        build(self.ref, 13, lambda key, seed: 0.0)

    def compare(self, four="timing-ineligible"):
        program = Path(__file__).with_name("window_study.py")
        result = subprocess.run([sys.executable, "-I", "-B", program, self.ref, self.eight,
                                 four, self.out], capture_output=True, text=True)
        self.assertEqual(result.returncode, 0, result.stderr)
        return read(self.out / "decision.csv")

    def test_shared_seed_uncertainty_and_tie(self):
        build(self.eight, 8, varied)
        build(self.four, 4, varied)
        decisions = self.compare(self.four)
        self.assertEqual(len(decisions), 2)
        cells = read(self.out / "cells.csv")
        self.assertEqual(len(cells), 28)
        self.assertEqual(len(read(self.out / "pairs.csv")), 2 * 14 * 64)
        # All cells move together. Treating cells as independent would shrink the SE.
        for row in decisions + cells:
            self.assertAlmostEqual(float(row["mean_log_ratio"]), 0.1)
            self.assertAlmostEqual(float(row["se"]), 0.02 / math.sqrt(63))
            self.assertAlmostEqual(float(row["lower"]), 0.1 - 1.998341 * 0.02 / math.sqrt(63))
        self.assertEqual([r["selected_window"] for r in decisions], ["4", "4"])

    def test_mixed_outcomes_and_timing_ineligible_arm(self):
        self.ref = self.ref.with_name("reference-with-failures")
        build(self.ref, 13, lambda key, seed: None if key == SAMPLE and seed < 79503 else 0.0)

        def gain(key, seed):
            return None if key == SAMPLE and seed in (79502, 79503) else varied(key, seed)

        build(self.eight, 8, gain)
        eight, four = self.compare()
        self.assertEqual((eight["selected_window"], eight["status"]), ("13", "lost delivery"))
        self.assertEqual(four["status"], "timing-ineligible")
        cell = next(r for r in read(self.out / "cells.csv") if self.sample(r))
        self.assertEqual([cell[k] for k in ("both", "reference_only", "candidate_only", "neither")],
                         ["61", "1", "1", "1"])
        self.assertEqual(cell["df"], "60")
        self.assertAlmostEqual(float(cell["mean_reference_bps"]), 1024 * 62 / 64)
        pairs = [r for r in read(self.out / "pairs.csv") if self.sample(r)]
        self.assertEqual([r["log_ratio"] for r in pairs[:3]], ["", "", ""])
        self.assertEqual([int(pairs[i]["seed"]) for i in range(3)], [79501, 79502, 79503])
        self.assertEqual(float(pairs[0]["reference_bps"]), 0)
        self.assertGreater(float(pairs[0]["candidate_bps"]), 0)

    @staticmethod
    def sample(row):
        return (row["channel"], int(float(row["snr_db"])), int(row["file_bytes"])) == SAMPLE

    def test_one_bad_cell_blocks_the_faster_window(self):
        build(self.eight, 8, varied)
        build(self.four, 4, lambda k, s: varied(k, s) + (-0.13 if k == SAMPLE else 0.2))
        eight, four = self.compare(self.four)
        self.assertGreater(float(four["mean_log_ratio"]), float(eight["mean_log_ratio"]))
        self.assertEqual((four["status"], eight["selected_window"]), ("cell bound", "8"))

    def test_larger_mean_wins_even_when_the_other_window_is_smaller(self):
        build(self.eight, 8, lambda k, s: varied(k, s) * 2)
        build(self.four, 4, varied)
        eight, four = self.compare(self.four)
        self.assertEqual((eight["status"], four["status"]), ("eligible", "eligible"))
        self.assertEqual(eight["selected_window"], "8")

    def test_a_partial_grid_cannot_make_a_decision(self):
        self.eight.mkdir()
        sweep(self.eight / "only", SAMPLE, 8, varied)
        self.refuse("incomplete window")

    def test_refuse_short_calls_even_with_valid_fallback_evidence(self):
        self.eight.mkdir()
        folder = self.eight / "only"
        sweep(folder, SAMPLE, 8, varied)
        plan, calls = folder / "summary.csv", folder / "calls.csv"
        write(plan, [dict(row, caller_short=1, callee_short=0) for row in read(plan)])
        write(calls, [dict(row, short_done=0, fallback=1) for row in read(calls)])
        self.refuse("short attempts outside window plan")

    def test_refuse_malformed_data_before_writing(self):
        build(self.eight, 8, varied)
        folder = self.eight / "good-10-16384"
        path = folder / "summary.csv"
        summary, = read(path)
        for field, value, error in (("ofdm_window", 13, "ofdm_window"),
                                    ("audit_invalid", 1, "audit"),
                                    ("timeout_samples", 0, "timeout"),
                                    ("transfer_bps", 1, "transfer rate"),
                                    ("keying", "vox", "keying"),
                                    ("dial_hz", 1, "radio"),
                                    ("initial_rung", 5, "settings")):
            with self.subTest(field=field):
                write(path, [dict(summary, **{field: value})])
                self.refuse(error)
        write(path, [summary])
        calls = folder / "calls.csv"
        original = read(calls)
        for key, value, issue in (("seed", "79401", "seed"), ("arm", "hold", "arm"),
                                  ("elapsed_s", 1801, "deadline"), ("sent_rungs", "5=1 14=1", "rung"),
                                  ("transfer_s", "", "transfer_s"), ("first_sent_rung", 4, "rung")):
            with self.subTest(field=key):
                write(calls, [dict(original[0], **{key: value}), *original[1:]])
                self.refuse(issue)
        write(calls, original[:-1])
        self.refuse("missing seed")
        write(calls, original)
        shutil.copytree(folder, self.eight / "extra")
        self.refuse("duplicate window cell")

    def refuse(self, problem):
        with self.assertRaisesRegex(ValueError, problem):
            study.study(self.ref, self.eight, Path("timing-ineligible"), self.out)
        self.assertFalse(self.out.exists())


if __name__ == "__main__":
    unittest.main()
