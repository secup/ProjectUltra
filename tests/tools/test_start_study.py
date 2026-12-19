"""Synthetic start comparisons with matched file bytes, clocks and air records."""

from collections import Counter
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from test_paired_calls import audited, read, write  # noqa: E402
import start_study  # noqa: E402


def logs(root, seed, state, rung, totals):
    station = ["sample,station,event,rung,epoch,file_begin,file_end", "0,A,calling,,,,"]
    timeline = ["start,end,station,category,kind,rung,detail"]
    start = 0

    def slice_to(end, category="listen", air=",,,-"):
        nonlocal start
        sender = "A" if category != "listen" else ""
        timeline.append(f"{start},{end},{sender},{category}{air}")
        totals[category] += end - start
        start = end

    connected = state != "setup"
    if connected:
        station.extend(("479520,B,connected,,,,", "480000,A,connected,,,,"))
    turns = {"setup": 0, "no_data": 0, "ready": 1, "retry": 2}[state]
    for turn in range(1, turns + 1):
        ok = turn == turns
        end = 48000 * (10 + 20 * turn)
        station.append(f"{end},A,data_sent,{rung},,,")
        detail = f",DATA,{rung},turn={turn} epoch=0"
        slice_to(end - 150)
        slice_to(end - 120, "data_head", detail)
        slice_to(end - 10, "useful" if ok else "lost",
                 detail + f" slot=0 seq=0 bytes=0..24 accepted={int(ok)}")
        slice_to(end, "data_head", detail)
    elapsed = {"setup": 10, "no_data": 20, "ready": 40, "retry": 60}[state]
    end = elapsed * 48000
    if turns:
        station.extend((f"{end - 480},B,file_received,,,,", f"{end},A,file_sent,,,,"))
    elif connected:
        station.extend((f"{end - 480},B,disconnected,,,,", f"{end},A,transfer_failed,,,,"))
    else:
        station.append(f"{end},A,call_failed,,,,")
    slice_to(end)
    for prefix, lines in (("", station), ("timeline-", timeline)):
        (root / f"{prefix}0-{seed}.csv").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return dict(seed=seed, connect_s=10 if connected else "", elapsed_s=elapsed,
                sent_rungs=f"{rung}={turns}" if turns else "", first_sent_rung=rung if turns else "",
                delivered_bytes=16 if turns else 0, transfer_s=elapsed - 10 if turns else "",
                stream_bytes=24 if connected else 0, item_bytes=24, header_bytes=8)


def generate(root, auto):
    root.mkdir()
    common = dict(direction="ab", snr_db=5, snr_ba_db=5, level_ab="none", level_ba="none",
                  geometry="wide", arm="commands", policy="provisional")
    states = ["ready", "ready", "ready", "setup", "no_data"] if auto else [
        "ready", "retry", "setup", "ready", "no_data"]
    calls, totals = [], Counter()
    for seed, state in enumerate(states, 5001):
        rung = 4 if auto else 1
        event = logs(root, seed, state, rung, totals)
        calls.append(dict(cell=0, level_trace="none", short_done=0, fallback=0,
                          picked_rung=rung if auto and event["connect_s"] else "", **common, **event))
    summary = dict(channel="good", trace="station_only", initial_rung="auto" if auto else 1,
                   raw_bps="" if auto else 64, file_bytes=16, first_seed=5001, seeds=5,
                   peak=0.5, clock_ppm=0, dial_hz=0, keying="ptt", ofdm_window=13,
                   occupied_hz=2765.625, shannon_bps=5600, caller_short=0, callee_short=0,
                   timeout_samples=86400000, failures=2, failed_s=30, **common)
    summary["pooled_bps"] = 384 / sum(c["elapsed_s"] for c in calls)
    summary["transfer_bps"] = 384 / sum(c["transfer_s"] or 0 for c in calls)
    write(root / "calls.csv", calls[::-1] if auto else calls)
    write(root / "summary.csv", [summary])
    summary = audited(root)[0]
    for name, count in totals.items():
        summary[f"audit_{name}_samples"] = count
    write(root / "summary.csv", [summary])


class StartStudy(unittest.TestCase):
    def setUp(self):
        temporary = TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        root = Path(temporary.name)
        self.fixed, self.auto, self.out = root / "fixed", root / "auto", root / "scores"
        generate(self.fixed, False)
        generate(self.auto, True)

    def report(self):
        start_study.report(self.fixed, self.auto, self.out)

    def test_compares_whole_calls_and_reports_both_directions_of_loss(self):
        self.report()
        row, = read(self.out / "summary.csv")
        self.assertEqual((row["lost_seeds"], row["gained_seeds"]), ("5004", "5003"))
        self.assertEqual((row["fixed_delivered"], row["auto_delivered"]), ("3", "3"))
        self.assertEqual((row["fixed_accepted"], row["auto_accepted"]), ("2", "3"))
        self.assertEqual((row["fixed_miss"], row["auto_miss"]), ("1", "0"))
        self.assertEqual((row["auto_no_connection"], row["auto_no_data"]), ("1", "1"))
        self.assertAlmostEqual(float(row["mean_delta_charged_s"]), -4)
        self.assertAlmostEqual(float(row["mean_delta_bps"]), (128 / 40 - 128 / 60) / 5)
        pairs = read(self.out / "pairs.csv")
        self.assertEqual([p["seed"] for p in pairs], list(map(str, range(5001, 5006))))
        self.assertEqual([float(p["delta_charged_s"]) for p in pairs], [0, -20, -1760, 1760, 0])
        self.assertEqual((pairs[0]["fixed_first"], pairs[0]["auto_first"]), ("1", "4"))
        self.assertEqual(pairs[2]["fixed_first"], "")

    def test_refuses_wrong_settings_and_missing_audit(self):
        path = self.fixed / "summary.csv"
        summary, = read(path)
        for key, wrong in (("raw_bps", "nan"), ("shannon_bps", "1000"),
                           ("timeout_samples", "1"), ("audit_invalid", "1"),
                           ("initial_rung", "4"), ("ofdm_window", "8"), ("caller_short", "1")):
            with self.subTest(field=key):
                write(path, [{**summary, key: wrong}])
                with self.assertRaises(ValueError):
                    self.report()
                self.assertFalse(self.out.exists())

    def test_refuses_missing_pick(self):
        path = self.auto / "calls.csv"
        calls = read(path)
        calls[-1]["picked_rung"] = ""
        write(path, calls)
        with self.assertRaisesRegex(ValueError, "picked_rung"):
            self.report()

    def test_requires_air_and_station_agreement(self):
        path = self.auto / "timeline-0-5001.csv"
        path.write_text(path.read_text(encoding="utf-8").replace("DATA,4", "DATA,5"),
                        encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "DATA"):
            self.report()
        self.assertFalse(self.out.exists())

    def test_refuses_extra_timeline(self):
        (self.auto / "timeline-0-5006.csv").touch()
        with self.assertRaisesRegex(ValueError, "unexpected tables"):
            self.report()

    def test_does_not_replace_output(self):
        self.out.mkdir()
        with self.assertRaises(FileExistsError):
            self.report()


if __name__ == "__main__":
    unittest.main()
