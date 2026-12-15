"""Synthetic receiver A/Bs with matched calls and known ratios of totals."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(__file__).with_name("compare_receivers.py")


def write(path, records):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=records[0].keys())
        writer.writeheader()
        writer.writerows(records)


def read(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def fixture(root, candidate=False):
    # Four easy calls and four hard ones. The second receiver delivers all
    # eight yet uses enough extra airtime to lower its pooled rate.
    root.mkdir()
    calls = []
    for seed in range(1001, 1009):
        hard = seed >= 1005
        seconds = (5 if hard else 3) if candidate else (2 if hard else 1)
        delivered = 0 if hard and not candidate else 16
        calls.append(dict(cell=0, seed=seed, snr_db=8, elapsed_s=seconds, sent_rungs="4=1",
                          delivered_bytes=delivered, covered_bytes=16, acknowledged_bytes=delivered,
                          file_verdict="exact" if delivered else "corrupt"))
        trace = ("sample,station,event,turn,rx_burst,slots,rung,file_begin,file_end,ack_rung,"
                 "offset,length,disposition\n100,A,data_sent,1,,1,4,,,,,,\n"
                 "100,A,member,1,,,,,,,0,24,\n200,B,decoded,,,,,,,,,,\n"
                 "200,B,covered,,,,,0,16,,0,24,\n")
        if delivered:
            trace += ("200,B,file_received,,,,,,,,,,\n300,B,ack_sent,1,,,,,,0,,,\n"
                      "400,A,ack_disposition,1,,,,,,,,,applied\n"
                      "400,A,acknowledged,1,,,,0,16,,0,24,\n"
                      f"{seconds * 48000},A,file_sent,,,,,,,,,,\n")
        else:
            trace += ("200,B,file_corrupt,,,,,,,,,,\n400,A,ack_disposition,1,,,,,,,,,missed\n"
                      f"{seconds * 48000},A,transfer_failed,,,,,,,,,,\n")
        (root / f"0-{seed}.csv").write_text(trace, encoding="utf-8")
    write(root / "calls.csv", calls[::-1] if candidate else calls)
    write(root / "summary.csv", [dict(
        arm="hold", policy="no_receiver_commands", channel="poor", trace="call_trace",
        snr_db=8, initial_rung=4, file_bytes=16, geometry="wide", peak=0.5, clock_ppm=0,
        dial_hz=0, keying="ptt", timeout_samples=480000, occupied_hz=2765.625, raw_bps=1229,
        shannon_bps=8218, first_seed=1001, seeds=8, pooled_bps=32 if candidate else 512 / 12,
        failures=0 if candidate else 4, failed_s=0 if candidate else 8,
        corrupt_files=0 if candidate else 4)])


def add_counts(root, active=False):
    calls = read(root / "calls.csv")
    for call in calls:
        n = int(active and call["seed"] == "1005")
        call.update(reread=n, rescued=n)
        path = root / f"0-{call['seed']}.csv"
        events = read(path)
        for e in events:
            e.update(chirp_at="", epoch="", decoded="", failed="", reread="", rescued="",
                     reread_attempted="", reread_accepted="")
        events[0].update(rx_burst=1)
        heard = next(e for e in events if e["event"] == "decoded")
        heard.update(chirp_at=10, reread_attempted=n, reread_accepted=n)
        events.insert(2, dict(heard, event="descriptor", sample=150,
                              reread_attempted="", reread_accepted=""))
        events.append(dict(events[2], event="settled", turn=1, rx_burst=1, sample=200,
                           rung=4, epoch=0, decoded=1, failed=0, reread=n, rescued=n))
        write(path, events)
    write(root / "calls.csv", calls)
    row, = read(root / "summary.csv")
    write(root / "summary.csv", [dict(row, reread=int(active), rescued=int(active))])


def connection_cell(root, ppm):
    # Only two callers connect. All eight transfers time out, even the
    # two with a connection. At +100 ppm, A counts 19999 samples and B
    # counts 20001 for every 20000 on the air. Reverse them at -100 ppm.
    a, b = (19999, 20001) if ppm > 0 else (20001, 19999)
    calls = read(root / "calls.csv")
    for call in calls:
        seed = int(call["seed"])
        periods = {1001: 1, 1002: 2}.get(seed)
        events = "sample,station,event\n"
        if periods:
            events += f"{a * periods},A,connected\n"
            if periods == 1:
                events += f"{2 * a},A,disconnected\n{3 * a},A,connected\n"
        elif seed == 1003:
            events += f"{b},B,connected\n"
        (root / f"0-{seed}.csv").write_text(events, encoding="utf-8")
        call.update(elapsed_s=2, sent_rungs="", delivered_bytes=0, file_verdict="none",
                    covered_bytes=0, acknowledged_bytes=0,
                    connect_s=periods * 20000 / 48000 if periods else "")
    write(root / "calls.csv", calls)
    row, = read(root / "summary.csv")
    row.update(clock_ppm=ppm, timeout_samples=96000, pooled_bps=0, failures=8, failed_s=16,
               corrupt_files=0, connect_s=30000 / 48000)
    write(root / "summary.csv", [row])


class Receivers(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.a, self.b, self.out = [Path(temp.name) / k for k in ("a", "b", "out")]
        fixture(self.a)
        fixture(self.b, candidate=True)

    def compare(self, error=None, require_reread=False):
        command = [sys.executable, "-I", "-B", PROGRAM, self.a, self.b, self.out]
        if require_reread:
            command.append("--require-reread")
        result = subprocess.run(command, capture_output=True, text=True, timeout=15)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
            self.assertFalse(self.out.exists())

    def test_first_caller_connection_on_each_clock(self):
        for ppm in (100, -100):
            with self.subTest(ppm=ppm):
                self.out = self.a.parent / f"out-{ppm}"
                for root in (self.a, self.b):
                    connection_cell(root, ppm)
                self.compare()

    def test_connection_requires_the_callers_event(self):
        for root in (self.a, self.b):
            connection_cell(root, 100)
        path = self.a / "calls.csv"
        calls = read(path)
        for index, seconds in ((0, ""), (0, "nan"), (0, 19999 / 48000), (0, 60000 / 48000),
                               (2, 20000 / 48000), (3, 0)):
            with self.subTest(index=index, seconds=seconds):
                changed = calls.copy()
                changed[index] = dict(calls[index], connect_s=seconds)
                write(path, changed)
                self.compare("connect")
        write(path, [{k: v for k, v in c.items() if k != "connect_s"} for c in calls])
        self.compare("connect")

    def test_mean_includes_failed_transfers_but_excludes_unconnected_calls(self):
        for root in (self.a, self.b):
            connection_cell(root, -100)
        path = self.b / "summary.csv"
        row, = read(path)
        for seconds in ("", "inf", 60000 / 8 / 48000, 30000.375 / 48000):
            with self.subTest(seconds=seconds):
                write(path, [dict(row, connect_s=seconds)])
                self.compare("connect")
        del row["connect_s"]
        write(path, [row])
        self.compare("connect")

    def test_no_caller_connection_leaves_the_mean_blank(self):
        for root in (self.a, self.b):
            connection_cell(root, 100)
            path = root / "calls.csv"
            write(path, [dict(call, connect_s="") for call in read(path)])
            for seed in (1001, 1002):
                (root / f"0-{seed}.csv").write_text("sample,station,event\n", encoding="utf-8")
        self.compare("unexpected connect time")
        for root in (self.a, self.b):
            path = root / "summary.csv"
            write(path, [dict(row, connect_s="") for row in read(path)])
        self.compare()

    def test_delivery_requires_a_connection_in_timed_reports(self):
        for name in ("calls.csv", "summary.csv"):
            path = self.a / name
            write(path, [dict(row, connect_s="") for row in read(path)])
        self.compare("delivery without connection")

    def test_connection_must_be_within_the_call(self):
        for root in (self.a, self.b):
            connection_cell(root, 100)
        (self.a / "0-1001.csv").write_text("sample,station,event\n99995,A,connected\n",
                                           encoding="utf-8")
        calls = read(self.a / "calls.csv")
        calls[0]["connect_s"] = 100000 / 48000
        write(self.a / "calls.csv", calls)
        self.compare("connection after call")

    def test_gain_is_matched_but_clipping_can_differ(self):
        for folder, gain, hits in ((self.a, -40, 0), (self.b, 10, 3)):
            row, = read(folder / "summary.csv")
            write(folder / "summary.csv", [dict(row, rx_gain_db=gain)])
            calls = read(folder / "calls.csv")
            write(folder / "calls.csv", [dict(c, a_clipped_samples=hits, b_clipped_samples=0)
                                         for c in calls])
        self.compare("different rx_gain_db")
        row, = read(self.a / "summary.csv")
        write(self.a / "summary.csv", [dict(row, rx_gain_db=10)])
        self.compare()
        row, = read(self.out / "summary.csv")
        self.assertEqual(float(row["rx_gain_db"]), 10)

    def test_only_an_observed_reread_can_prove_the_mechanism_ran(self):
        self.compare("missing reread evidence", require_reread=True)
        add_counts(self.a)
        add_counts(self.b)
        self.compare("candidate never attempted", require_reread=True)
        # Rebuild just the changed receiver's evidence.
        fixture_dir = self.b.parent / "active"
        fixture(fixture_dir, candidate=True)
        add_counts(fixture_dir, active=True)
        self.a, self.b = fixture_dir, self.a
        self.compare("reread in baseline", require_reread=True)
        self.a, self.b = self.b, self.a
        self.compare(require_reread=True)
        summary, = read(self.out / "summary.csv")
        self.assertEqual((summary["baseline_reread"], summary["candidate_reread"],
                          summary["candidate_rescued"]), ("0", "1", "1"))
        pairs = read(self.out / "pairs.csv")
        self.assertEqual([p["seed"] for p in pairs if p["candidate_rescued"] == "1"], ["1005"])

    def test_unsettled_attempt_still_disqualifies_the_baseline(self):
        add_counts(self.a)
        add_counts(self.b, active=True)
        # A failed retry at a different anchor before settlement. None of
        # the settled counts change, but this baseline ran the candidate.
        path = self.a / "0-1001.csv"
        rows = read(path)
        heard = next(e for e in rows if e["event"] == "decoded")
        rows.insert(2, dict(heard, event="failed", sample=90, chirp_at=5, reread_attempted=1))
        write(path, rows)
        self.compare("reread in baseline", require_reread=True)

    def test_trace_call_and_cell_must_agree_on_the_rescues(self):
        add_counts(self.a)
        add_counts(self.b, active=True)
        path = self.b / "0-1005.csv"
        rows = read(path)
        for event, changes, error in (("decoded", dict(reread_attempted=0), "invalid member"),
                                      ("settled", dict(reread=2), "wrong reread count"),
                                      ("settled", dict(rescued=0), "impossible rescue count"),
                                      ("settled", dict(rescued=2), "impossible rescue count")):
            with self.subTest(changes=changes):
                write(path, [dict(e, **changes) if e["event"] == event else e for e in rows])
                self.compare(error)
        write(path, rows)
        calls = read(self.b / "calls.csv")
        write(self.b / "calls.csv", [dict(c, rescued=0) for c in calls])
        self.compare("wrong call rescued")
        write(self.b / "calls.csv", calls)
        row, = read(self.b / "summary.csv")
        write(self.b / "summary.csv", [dict(row, reread=0)])
        self.compare("wrong cell reread")

    def test_more_deliveries_but_lower_pooled_rate(self):
        self.compare()
        pairs = read(self.out / "pairs.csv")
        self.assertEqual([int(p["seed"]) for p in pairs], list(range(1001, 1009)))
        self.assertEqual(pairs[-1]["baseline_verdict"], "corrupt")
        self.assertEqual(pairs[-1]["candidate_verdict"], "exact")
        self.assertEqual(float(pairs[-1]["delta_elapsed_s"]), 3)
        summary, = read(self.out / "summary.csv")
        self.assertEqual(int(summary["baseline_corrupt_files"]), 4)
        self.assertEqual(int(summary["candidate_corrupt_files"]), 0)
        self.assertEqual(summary["candidate_reread"], "")
        self.assertEqual(float(summary["baseline_failed_s"]), 8)
        self.assertAlmostEqual(float(summary["mean_delta_bps"]), 64 / 3 + 64 / 5 - 64)
        self.assertAlmostEqual(float(summary["pooled_delta_bps"]), 32 - 512 / 12)
        # Nearest ranks contain seven and one easy calls respectively. The
        # two denominators must use the same mixture within each draw.
        self.assertAlmostEqual(float(summary["pooled_low95"]), 1024 / 26 - 896 / 9)
        self.assertAlmostEqual(float(summary["pooled_high95"]), 1024 / 38 - 128 / 15)

    def test_controller_and_receiver_reports_use_the_same_paired_airtime(self):
        # Keep the total 32 seconds but move time from easy to hard calls.
        # Mean call rate rises while delivered bits per second of airtime fall.
        calls = read(self.b / "calls.csv")
        for call in calls:
            seconds = 1 if int(call["seed"]) < 1005 else 7
            call["elapsed_s"] = seconds
            path = self.b / f"0-{call['seed']}.csv"
            events = read(path)
            events[-1]["sample"] = seconds * 48000
            write(path, events)
        write(self.b / "calls.csv", calls)
        self.compare()
        reference, = read(self.out / "summary.csv")
        plan, = read(self.b / "summary.csv")
        write(self.b / "summary.csv", [dict(plan, arm="commands", policy="ofdm_rate_commands")])
        out = self.out.parent / "controller"
        subprocess.run([sys.executable, "-I", "-B", PROGRAM.with_name("paired_calls.py"),
                        self.a, self.b, out], check=True, timeout=15)
        result, = read(out / "summary.csv")
        self.assertAlmostEqual(float(result["mean_delta_bps"]), 64 / 7)
        self.assertAlmostEqual(float(result["pooled_delta_bps"]), 32 - 512 / 12)
        for key in ("pooled_delta_bps", "pooled_low95", "pooled_high95"):
            self.assertEqual(result[key], reference[key])

    def test_only_hold_on_matched_settings_with_integrity_evidence(self):
        path = self.b / "summary.csv"
        original, = read(path)
        for fields, error in (({"arm": "commands"}, "wrong arm"),
                              ({"policy": "commands"}, "commands enabled"),
                              ({"initial_rung": 7}, "wrong starting rung"),
                              ({"dial_hz": 1}, "different dial_hz"),
                              ({"corrupt_files": 1}, "wrong corrupt file count")):
            with self.subTest(fields=fields):
                write(path, [{**original, **fields}])
                self.compare(error)
        del original["corrupt_files"]
        write(path, [original])
        self.compare("missing file integrity data")

    def test_validate_each_seed_and_each_receiver_trace(self):
        path = self.a / "calls.csv"
        records = read(path)
        write(path, records[:-1] + records[:1])
        self.compare("duplicate seed")
        write(path, records)
        log = self.b / "0-1005.csv"
        log.write_text(log.read_text().replace("file_sent", "transfer_failed"))
        self.compare("delivery disagrees with station verdicts")

    def test_file_total_must_follow_the_receiver_stream(self):
        path = self.b / "0-1001.csv"
        events = read(path)
        next(e for e in events if e["event"] == "covered")["length"] = "16"
        write(path, events)
        self.compare("wrong covered file interval")

    def test_sender_credit_belongs_to_the_accepting_window(self):
        path = self.b / "0-1001.csv"
        original = read(path)
        for field, value in (("sample", "401"), ("turn", "2"), ("disposition", "missed")):
            with self.subTest(field=field):
                events = [row.copy() for row in original]
                kind = "ack_disposition" if field == "disposition" else "acknowledged"
                next(e for e in events if e["event"] == kind)[field] = value
                write(path, events)
                self.compare("acknowledged outside its ACK window")
        next(e for e in original if e["event"] == "ack_disposition")["disposition"] = "own_rung"
        write(path, original)
        self.compare()

    def test_short_cell_cannot_support_a_receiver_comparison(self):
        path = self.b / "summary.csv"
        row, = read(path)
        write(path, [dict(row, seeds=7)])
        calls = self.b / "calls.csv"
        write(calls, read(calls)[1:])
        self.compare("eight paired seeds")

    def test_profiles_must_match_and_cover_the_deadline_even_after_early_delivery(self):
        knots = [dict(time_s=t, level_db=0.25 * t) for t in range(11)]
        for root in (self.a, self.b):
            summary = root / "summary.csv"
            row, = read(summary)
            write(summary, [dict(row, channel="poor/qsb-3-60", snr_reference="pep_over_noise_3khz")])
            for seed in range(1001, 1009):
                write(root / f"levels-{seed}.csv", knots)
        name = "levels-1008.csv"
        path = self.b / "summary.csv"
        row, = read(path)
        write(path, [dict(row, snr_reference="other")])
        self.compare("wrong SNR reference")
        write(path, [row])
        write(self.b / name, knots[:-1])
        self.compare("different levels")
        for bad, error in ((knots[:-1], "before timeout"), (knots[1:], "level origin"),
                           (knots[:2] + knots[3:], "one-second knot"),
                           (knots[:2] + knots[1:], "invalid level"),
                           (knots[:-1] + [dict(time_s=10, level_db="nan")], "invalid level")):
            with self.subTest(error=error):
                for root in (self.a, self.b):
                    write(root / name, bad)
                self.compare(error)
        for root in (self.a, self.b):
            write(root / name, knots)
        self.compare()
        summary, = read(self.out / "summary.csv")
        self.assertEqual(summary["channel"], "poor/qsb-3-60")

    def test_cannot_pair_a_run_with_itself(self):
        self.b = self.a
        self.compare("two report directories")


if __name__ == "__main__":
    unittest.main()
