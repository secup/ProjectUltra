"""Synthetic S5a cells using the whole-call CSV reader. No station runs."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import estimate, load
from s5a import analyze
from test_paired_calls import audited, write


# 100 bytes delivered in 100 s gives 8 bps. Negative times represent failed
# setups. Zero is a connected timeout. All numbers are synthetic.
BASE = [100] * 5
FIRST = 1001


def fixture(folder, arm, times, rung):
    folder.mkdir()
    policy = "provisional" if arm == "commands" else "no_receiver_commands"
    common = dict(arm=arm, policy=policy, geometry="wide", snr_db=10, snr_ba_db=10,
                  direction="ab", level_ab="none", level_ba="none")
    rows = []
    for seed, seconds in enumerate(times, FIRST):
        sent, up = seconds > 0, seconds >= 0
        rows.append(dict(common, cell=0, seed=seed, elapsed_s=abs(seconds) or 1800,
                         connect_s=4 if up else "", transfer_s=seconds - 4 if sent else "",
                         delivered_bytes=100 if sent else 0, sent_rungs=f"{rung}=1" if up else "",
                         level_trace="none", picked_rung="", first_sent_rung=rung if up else "",
                         short_done=0, fallback=0, item_bytes=108, header_bytes=8,
                         stream_bytes=108 if up else 0, settled_rungs=f"{rung}x1" if up else "",
                         climbs=0, judged_climbs=0, failed_climbs=0, repeated_climbs=0,
                         drops=0, failed_climb_cost_bytes=0, repeated_climb_cost_bytes=0))
    mean, low, high = estimate([800 / t if t > 0 else 0 for t in times])
    bits = 800 * sum(t > 0 for t in times)
    span = sum(t - 4 for t in times if t > 0)
    failed = [abs(t) or 1800 for t in times if t <= 0]
    elapsed = sum(r["elapsed_s"] for r in rows)
    summary = dict(common, channel="good", trace="station_only", initial_rung=rung,
                   file_bytes=100, peak=0.5, dial_hz=0, clock_ppm=0, keying="ptt",
                   timeout_samples=1800 * 48000, caller_short=0, callee_short=0, ofdm_window=13,
                   first_seed=FIRST, seeds=len(times), occupied_hz=2765.625, shannon_bps=9000,
                   raw_bps=46.875 if rung == 1 else 1229.1666666666667,
                   mean_bps=mean, mean_low95=low, mean_high95=high, pooled_bps=bits / elapsed,
                   transfer_bps=bits / span if bits else "", failures=len(failed),
                   failed_s=sum(failed), connect_s=4 if any(t >= 0 for t in times) else "",
                   audit_capacity_bytes=150 * len(times), audit_members=3 * len(times),
                   audit_duplicates=0, audit_ack_deaf_s=0, audit_data_deaf_s=0,
                   audit_control_deaf_s=0, audit_clipped_s=0)
    write(folder / "summary.csv", [summary])
    write(folder / "calls.csv", rows if arm == "hold" else rows[::-1])
    audited(folder)
    cell, = load(folder, arm).values()
    return cell


def repeat(record):
    record.update(sent_rungs="4=3 5=2", settled_rungs="4x1 5x1 4x1 5x1 4x1",
                  climbs="2", judged_climbs="2", failed_climbs="2", repeated_climbs="1",
                  drops="2", failed_climb_cost_bytes="250", repeated_climb_cost_bytes="125")


class CellTest(unittest.TestCase):
    def pair(self, hold=BASE, commands=BASE, rung=4):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        base = Path(tmp.name)
        return (fixture(base / "hold", "hold", hold, rung),
                fixture(base / "commands", "commands", commands, rung))

    def test_tie_at_a_fixed_robust_start(self):
        result = analyze(*self.pair(rung=1))
        self.assertEqual(result["verdict"], "no_regression")
        self.assertEqual(result["audit"], "clean")
        self.assertEqual(result["commands_mean_bps"], 8)
        self.assertEqual(result["hold_mean_bps"], 8)
        self.assertEqual(result["commands_connect_s"], 4)
        for name in ("mean_delta_bps", "bps_low95", "bps_high95", "commands_half_width_bps"):
            self.assertEqual(result[name], 0)
        self.assertFalse(result["bound_campaign"] or result["c_retry_campaign"])

    def test_floor_without_connections(self):
        result = analyze(*self.pair([-30] * 5, [-60] * 5))
        self.assertEqual(result["verdict"], "floor")
        self.assertEqual(result["hold_connect_s"], "")
        self.assertEqual(result["commands_connected"], 0)
        self.assertEqual(result["commands_failures"], 5)
        self.assertEqual(result["commands_failed_s"], 300)
        self.assertEqual(result["loss_seeds"], "")
        self.assertEqual(result["gain_seeds"], "")

    def test_lost_delivery_takes_precedence_even_with_net_gains(self):
        result = analyze(*self.pair([100, -70, -60, -90, 200], [-70, 100, 100, 100, 100]))
        self.assertEqual(result["loss_seeds"], "1001")
        self.assertEqual(result["gain_seeds"], "1002 1003 1004")
        self.assertEqual(result["verdict"], "lost_delivery")
        self.assertGreater(result["mean_delta_bps"], 0)
        self.assertEqual(result["hold_mean_bps"], 12 / 5)
        self.assertEqual(result["hold_elapsed_s"], 520)
        self.assertEqual(result["hold_failed_s"], 220)
        self.assertEqual(result["commands_failures"], 1)
        self.assertEqual(result["commands_elapsed_s"], 470)

    def test_negative_mean_uses_strict_upper_bound(self):
        result = analyze(*self.pair(commands=[200, 100, 100, 100, 100]))
        self.assertEqual(result["mean_delta_bps"], -0.8)
        self.assertEqual(result["bps_low95"], -2.4)
        self.assertEqual(result["bps_high95"], 0)
        self.assertEqual(result["verdict"], "unresolved")
        self.assertEqual(analyze(*self.pair(commands=[200] * 5))["verdict"], "regression")

    def test_positive_mean_with_an_interval_across_zero(self):
        result = analyze(*self.pair(commands=[200, 50, 100, 100, 100]))
        self.assertGreater(result["mean_delta_bps"], 0)
        self.assertLess(result["bps_low95"], 0)
        self.assertEqual(result["verdict"], "no_regression")

    def test_shortfalls_use_per_call_elapsed_and_commands_half_width(self):
        # The paired difference has zero width. With only two 8 bps seeds,
        # an all-8 draw has probability (2/5)^5, below the 2.5% upper tail.
        times = [100, 200, 100, 200, 200]
        a, b = self.pair(times, times)
        first = b[2][FIRST].record
        repeat(first)
        first["repeated_climb_cost_bytes"] = "100"
        result = analyze(a, b)
        self.assertEqual(result["commands_mean_low95"], 4)
        self.assertEqual(result["commands_mean_high95"], 7.2)
        self.assertEqual(result["commands_half_width_bps"], 1.6)
        self.assertEqual(result["failed_climb_cost_bps"], 4)
        self.assertEqual(result["repeated_climb_cost_bps"], 1.6)
        self.assertTrue(result["bound_campaign"])
        self.assertFalse(result["c_retry_campaign"])
        first["repeated_climb_cost_bytes"] = "101"
        self.assertTrue(analyze(a, b)["c_retry_campaign"])
        first.update(failed_climb_cost_bytes="100", repeated_climb_cost_bytes="80")
        self.assertFalse(analyze(a, b)["bound_campaign"])

    def test_unjudged_return_and_connected_timeout_count_toward_exposure(self):
        a, b = self.pair(commands=[0, 100, 100, 100, 100])
        repeat(b[2][FIRST].record)
        b[2][FIRST + 1].record.update(sent_rungs="4=2 5=2", settled_rungs="4x1 5x1 4x1 5x1",
                                     climbs="2", judged_climbs="1", drops="1", failed_climbs="1",
                                     repeated_climbs="1", failed_climb_cost_bytes="12.5")
        result = analyze(a, b)
        self.assertEqual(result["commands_failed_s"], 1800)
        self.assertEqual(result["commands_connected"], 5)
        self.assertEqual(result["climbs"], 4)
        self.assertEqual(result["judged_climbs"], 3)
        self.assertEqual(result["failed_climbs"], 3)
        self.assertEqual(result["repeated_climbs"], 2)
        self.assertEqual(result["calls_with_failed_climb"], 2)
        self.assertEqual(result["calls_with_repeated_climb"], 2)
        self.assertEqual(result["failed_climb_cost_bytes"], 262.5)
        self.assertAlmostEqual(result["failed_climb_cost_bps"], (2000 / 1800 + 1) / 5)

    def test_clean_audit_keeps_diagnostics_and_refuses_failure_or_preview(self):
        a, b = self.pair()
        b[1].update(audit_duplicates="2", audit_clipped_s="0.125", audit_data_deaf_s="3")
        result = analyze(a, b)
        self.assertEqual(result["commands_duplicates"], 2)
        self.assertEqual(result["commands_data_deaf_s"], 3)
        self.assertEqual(result["commands_clipped_s"], 0.125)
        a[1]["audit_false_ack_failures"] = "1"
        with self.assertRaisesRegex(ValueError, "false_ack"):
            analyze(a, b)
        for _, summary, _ in (a, b):
            for field in list(summary):
                if field.startswith("audit_"):
                    del summary[field]
        with self.assertRaisesRegex(ValueError, "requires audited"):
            analyze(a, b)

    def test_invalid_reporting_and_different_cells(self):
        a, b = self.pair()
        for key, value in (("snr_db", "9"), ("policy", "scripted"), ("failed_s", "5"),
                           ("mean_high95", "9"), ("audit_capacity_bytes", "500"),
                           ("audit_clipped_s", "nan"), ("audit_duplicates", "30")):
            with self.subTest(key=key), self.assertRaises(ValueError):
                analyze(a, (b[0], dict(b[1], **{key: value}), b[2]))

    def test_counters_must_describe_possible_failed_and_repeated_peaks(self):
        a, b = self.pair()
        record = b[2][FIRST].record
        for key, value in (("failed_climbs", "3"), ("repeated_climbs", "0"),
                           ("failed_climb_cost_bytes", "inf"), ("failed_climb_cost_bytes", "0"),
                           ("repeated_climb_cost_bytes", "0"), ("repeated_climb_cost_bytes", "251"),
                           ("repeated_climb_cost_bytes", "-1"), ("drops", "1.0"),
                           ("settled_rungs", "4x1 5x1 4x1 6x1 4x1"),
                           ("settled_rungs", "4x1 5x0 4x1 5x1 4x1"), ("judged_climbs", "1")):
            repeat(record)
            record[key] = value
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                analyze(a, b)
        repeat(record)
        a[2][FIRST].record["failed_climb_cost_bytes"] = "2"
        with self.assertRaises(ValueError):
            analyze(a, b)

    def test_return_before_first_failure_is_not_a_retry(self):
        a, b = self.pair()
        record = b[2][FIRST].record
        repeat(record)
        record.update(failed_climbs="1", repeated_climbs="0", repeated_climb_cost_bytes="0")
        self.assertEqual(analyze(a, b)["repeated_climbs"], 0)
        del record["repeated_climb_cost_bytes"]
        with self.assertRaisesRegex(ValueError, "incomplete climb record"):
            analyze(a, b)


if __name__ == "__main__":
    unittest.main()
