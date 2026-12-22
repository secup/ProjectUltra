"""End-to-end paired estimates from short synthetic whole-call tables."""

import csv
import math
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest


PROGRAM = Path(__file__).with_name("paired_calls.py")
SECONDS = [1, 2, 4, 8, 10, 16, 32, 64, 128]


def write(path, data):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=data[0].keys())
        writer.writeheader()
        writer.writerows(data)


def read(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


def fixture(root, arm, cells=((3, "ab"), (12, "ab"))):
    root.mkdir()
    summary, calls = [], []
    # Different cell order and opposite seed order between arms.
    for index, (snr, direction) in enumerate(cells if arm == "hold" else cells[::-1]):
        cell = dict(snr_db=snr, direction=direction, snr_ba_db=snr, level_ab="none",
                    level_ba="none")
        policy = "no_receiver_commands" if arm == "hold" else "provisional"
        summary.append(dict(arm=arm, policy=policy, channel="good",
                            trace="station_only", initial_rung=4, file_bytes=16,
                            geometry="wide", peak=0.5, clock_ppm=0, dial_hz=0, keying="ptt",
                            timeout_samples=9600000, ofdm_window=13, occupied_hz=2765.625,
                            raw_bps=1229,
                            shannon_bps=4596 if snr == 3 else 11575, first_seed=1001, seeds=9,
                            **cell))
        for seed, seconds in enumerate(SECONDS, 1001):
            if (snr, direction) == cells[0] and arm == "hold":
                seconds = 10  # All A calls in this cell fail.
            calls.append(dict(cell=index, seed=seed, arm=arm, policy=policy, geometry="wide",
                              elapsed_s=seconds, connect_s="" if seconds == 10 else 0.5,
                              transfer_s="" if seconds == 10 else seconds / 2,
                              sent_rungs="" if seconds == 10 else "4=1",
                              delivered_bytes=0 if seconds == 10 else 16, level_trace="none", **cell))
    write(root / "summary.csv", summary)
    write(root / "calls.csv", calls if arm == "hold" else calls[::-1])


def audited(root):
    """Attach a consistent audit to the synthetic calls, including cells with no deliveries."""
    calls = read(root / "calls.csv")
    summary = read(root / "summary.csv")
    for index, row in enumerate(summary):
        row.update(audit_calls=row["seeds"], audit_invalid=0)
        for key in ("false_ack", "capacity", "shannon", "both_keyed", "late_key", "tiling"):
            row[f"audit_{key}_failures"] = 0
        for category in ("listen", "keying", "data_head", "duplicate", "useful", "redundant",
                         "refused", "deaf", "lost", "ack", "control", "both_keyed", "turnaround",
                         "dead", "close", "late", "open"):
            row[f"audit_{category}_samples"] = 0
        row["audit_listen_samples"] = sum(math.ceil(float(c["elapsed_s"]) * 48000)
                                          for c in calls if int(c["cell"]) == index)
    write(root / "summary.csv", summary)
    return summary


class PairedCalls(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.a, self.b, self.out = [Path(temp.name) / name for name in ("a", "b", "out")]
        fixture(self.a, "hold")
        fixture(self.b, "commands")

    def compare(self, error=None):
        result = subprocess.run([sys.executable, "-I", "-B", PROGRAM, self.a, self.b, self.out],
                                capture_output=True, text=True)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
            self.assertFalse(self.out.exists())

    def test_layouts_must_match_by_seed_even_for_failed_calls(self):
        a, b = self.a / "calls.csv", self.b / "calls.csv"
        # A 16-byte source. One seed uses a shorter stream in both directions.
        def layout(row):
            if row["seed"] == "1001":
                return dict(row, stream_bytes=19, header_bytes=12)
            return dict(row, stream_bytes=24, header_bytes=8)
        write(a, [layout(r) for r in read(a)])
        self.compare("different stream layout")
        original = [layout(r) for r in read(b)]
        write(b, [dict(r, stream_bytes=20) if r["seed"] == "1001" else r for r in original])
        self.compare("different stream layout")
        write(b, original)
        self.compare()

    def test_partial_layout_impossible_header_or_deflate_tie_is_refused(self):
        path = self.a / "calls.csv"
        original = read(path)
        for stream, header in ((24, None), (24, 12), (12, 12), (22, 8), (20, 9)):
            with self.subTest(stream=stream, header=header):
                fields = dict(stream_bytes=stream)
                if header is not None:
                    fields["header_bytes"] = header
                write(path, [dict(r, **fields) for r in original])
                self.compare("stream layout")

    def attempts(self, root, caller, callee):
        summary, calls = root / "summary.csv", root / "calls.csv"
        write(summary, [dict(row, caller_short=caller, callee_short=callee)
                        for row in read(summary)])
        write(calls, [dict(row, short_done=int(bool(caller and callee and row["connect_s"])),
                           fallback=int(bool(caller and not callee))) for row in read(calls)])

    def test_handshake_settings_must_match_by_role(self):
        self.attempts(self.a, 1, 0)
        self.attempts(self.b, 0, 1)
        self.compare("different short attempt counts")

    def test_matched_short_calls_can_have_different_fallback_outcomes(self):
        for root in (self.a, self.b):
            self.attempts(root, 1, 1)
        path = self.b / "calls.csv"
        write(path, [dict(row, short_done=0, fallback=1) for row in read(path)])
        self.compare()
        for row in read(self.out / "summary.csv"):
            self.assertEqual((row["caller_short"], row["callee_short"]), ("1", "1"))

    def test_impossible_or_missing_handshake_evidence_is_rejected(self):
        for root in (self.a, self.b):
            self.attempts(root, 1, 1)
        path = self.a / "calls.csv"
        calls = read(path)
        for flags, why in (((1, 1), "invalid short connection"), ((0, 0), "unreported handshake"),
                           (("", 0), "invalid handshake flags")):
            with self.subTest(flags=flags):
                write(path, [dict(row, short_done=flags[0], fallback=flags[1])
                             if row["connect_s"] else row for row in calls])
                self.compare(why)

    def layouts(self, root, fallback):
        self.attempts(root, 1, 1)
        records = read(root / "calls.csv")
        for row in records:
            # The same 16-byte file compresses on this seed in both arms.
            item, header = (19, 12) if row["seed"] == "1001" else (24, 8)
            connected = bool(row["connect_s"])
            short = connected and not fallback
            row.update(item_bytes=item, header_bytes=header, short_done=int(short),
                       fallback=int(fallback), stream_bytes=item + 18 * short if connected else 0)
        write(root / "calls.csv", records)

    def test_a_short_connection_pairs_with_a_fallback_or_a_failed_setup(self):
        self.layouts(self.a, False)
        self.layouts(self.b, True)
        path = self.b / "calls.csv"
        calls = read(path)
        write(path, [dict(r, item_bytes=20, stream_bytes=20) if r["seed"] == "1001" else r
                     for r in calls])
        self.compare("different stream layout")  # includes a setup failure in hold
        write(path, calls)
        self.compare()

    def test_only_an_actual_short_setup_includes_a_callsign(self):
        self.layouts(self.a, False)
        self.layouts(self.b, True)
        for root, connected, wrong in ((self.a, True, 24), (self.b, True, 42),
                                       (self.a, False, 24), (self.b, False, 42)):
            with self.subTest(root=root, connected=connected):
                path = root / "calls.csv"
                calls = read(path)
                row = next(r for r in calls if bool(r["connect_s"]) == connected
                           and r["header_bytes"] == "8")
                write(path, [dict(r, stream_bytes=wrong) if r is row else r for r in calls])
                self.compare("stream layout disagrees with setup")
                write(path, calls)

    def test_a_first_burst_carries_the_callsign_and_its_own_rung_however_it_ends(self):
        for root in (self.a, self.b):
            self.layouts(root, True)
            summary = root / "summary.csv"
            write(summary, [dict(r, initial_rung="auto", raw_bps="") for r in read(summary)])
            path = root / "calls.csv"
            # A fallback picks rung 1 after bursts at 4. An unconnected call sent bursts too.
            write(path, [dict(r, picked_rung="1" if r["connect_s"] else "", first_sent_rung="4",
                              sent_rungs="4=2 1=1" if r["connect_s"] else "4=2",
                              stream_bytes=int(r["item_bytes"]) + 18, first_burst=1)
                         for r in read(path)])
        path = self.b / "calls.csv"
        calls = read(path)
        for change, why in ((dict(first_burst=0), "stream layout disagrees with setup"),
                            (dict(first_burst="x"), "invalid handshake flags"),
                            (dict(first_sent_rung=""), "invalid first burst"),
                            (dict(first_sent_rung="5"), "absent from sent_rungs"),
                            (dict(stream_bytes=calls[0]["item_bytes"]), "stream layout")):
            for at in range(len(calls)):
                with self.subTest(change=change, seed=calls[at]["seed"]):
                    write(path, calls[:at] + [dict(calls[at], **change)] + calls[at + 1:])
                    self.compare(why)
        write(path, calls)
        # Nothing sent after the fallback's Connect, or the same rung picked again.
        for sent, pick in (("4=2", "1"), ("4=3", "4")):
            for root in (self.a, self.b):
                write(root / "calls.csv", [dict(r, sent_rungs=sent, picked_rung=pick)
                                           if r["connect_s"] else r
                                           for r in read(root / "calls.csv")])
            self.out = self.a.with_name(f"valid{pick}")
            self.compare()

    def test_only_a_verified_change_of_setup_explains_different_auto_picks(self):
        for root, pick in ((self.a, 4), (self.b, 5)):
            self.layouts(root, False)
            summary = root / "summary.csv"
            write(summary, [dict(r, initial_rung="auto", raw_bps="") for r in read(summary)])
            calls = root / "calls.csv"
            write(calls, [dict(r, picked_rung=pick if r["connect_s"] else "",
                               first_sent_rung=pick if r["sent_rungs"] else "",
                               sent_rungs=f"{pick}=1" if r["sent_rungs"] else "")
                          for r in read(calls)])
        self.compare("different picks")
        self.layouts(self.b, True)
        self.compare()

    def test_a_partial_or_mixed_layout_cannot_explain_a_prefix(self):
        self.layouts(self.a, False)
        self.layouts(self.b, True)
        path = self.b / "calls.csv"
        calls = read(path)
        for field in ("header_bytes", "stream_bytes", "short_done"):
            write(path, [{k: v for k, v in r.items() if k != field} for r in calls])
            self.compare("handshake" if field == "short_done" else "stream layout")
        old = [dict(r, stream_bytes=r["item_bytes"]) for r in calls]
        for row in old:
            del row["item_bytes"]
        write(path, old)
        self.compare("different stream layout")

    def test_matched_draws_and_failures(self):
        self.compare()
        first, second = read(self.out / "summary.csv")
        pairs = read(self.out / "pairs.csv")
        self.assertTrue(all(r["audit"] == "preview" for r in [first, second, *pairs]))
        self.assertEqual(len(pairs), 18)
        for i, seconds in enumerate(SECONDS):
            row = pairs[i]
            self.assertEqual(float(row["snr_db"]), 3)
            self.assertEqual(int(row["seed"]), 1001 + i)
            self.assertEqual(float(row["delta_bps"]), 0 if seconds == 10 else 128 / seconds)
            self.assertEqual(float(row["delta_elapsed_s"]), seconds - 10)
        # At 3 dB compare with C++ summarize(B) for rate and the same
        # SplitMix64 ranks (250, 9750) on the nine elapsed differences.
        # At 12 dB the arms vary strongly but each difference is zero.
        expected = {"mean_delta_bps": 255 / 9, "bps_low95": 58 / 9, "bps_high95": 520 / 9,
                    "mean_delta_elapsed_s": 175 / 9, "elapsed_low95_s": -2,
                    "elapsed_high95_s": 440 / 9}
        for key, value in expected.items():
            self.assertAlmostEqual(float(first[key]), value)
            self.assertEqual(float(second[key]), 0)

    def test_negative_deltas_when_b_loses_the_transfer(self):
        for src, arm in ((self.a, "commands"), (self.b, "hold")):
            for name in ("summary.csv", "calls.csv"):
                data = read(src / name)
                for row in data:
                    row["arm"] = arm
                    row["policy"] = "no_receiver_commands" if arm == "hold" else "provisional"
                write(src / name, data)
        self.a, self.b = self.b, self.a
        self.compare()
        _, row = read(self.out / "summary.csv")
        self.assertAlmostEqual(float(row["mean_delta_bps"]), -255 / 9)
        self.assertLess(float(row["bps_high95"]), 0)
        self.assertAlmostEqual(float(row["mean_delta_elapsed_s"]), -175 / 9)

    def test_incomplete_or_ambiguous_input(self):
        path = self.b / "calls.csv"
        data = read(path)
        for bad, message in ((data[1:], "missing seed"), (data + data[:1], "duplicate seed")):
            write(path, bad)
            self.compare(message)
        for changes, reason in (({"elapsed_s": "nan"}, "invalid duration"),
                                ({"delivered_bytes": 1}, "partial file"),
                                ({"snr_db": 12, "snr_ba_db": 12}, "wrong cell"),
                                ({"direction": "ba"}, "unexpected cell"),
                                ({"seed": 1200}, "unexpected seed")):
            write(path, [dict(data[0], **changes)] + data[1:])
            self.compare(reason)

    def test_the_transfer_span_agrees_with_its_own_row(self):
        # A's first cell fails every call; every other call in the fixture delivers.
        for root, delivered in ((self.b, True), (self.a, False)):
            path = root / "calls.csv"
            data = read(path)
            at = next(i for i, row in enumerate(data)
                      if (row["delivered_bytes"] != "0") == delivered)
            seconds = float(data[at]["elapsed_s"])
            if delivered:
                bad = (({"transfer_s": ""}, "transfer_s disagrees"),
                       ({"transfer_s": 0}, "invalid transfer_s"),
                       ({"transfer_s": seconds + 1}, "invalid transfer_s"))
            else:
                bad = (({"transfer_s": seconds / 2}, "transfer_s disagrees"),)
            for changes, reason in bad:
                with self.subTest(delivered=delivered, changes=changes):
                    write(path, data[:at] + [dict(data[at], **changes)] + data[at + 1:])
                    self.compare(reason)
            write(path, data)
        self.compare()

    def test_a_known_histogram_must_include_the_declared_first_rung(self):
        audited(self.a)
        audited(self.b)
        path = self.a / "calls.csv"
        rows = read(path)
        rows[0]["connect_s"] = "0.5"
        # Even a timeout can have sent DATA. A later drop can put a lower
        # rung first in this histogram, which is sorted by rung, not time.
        for sent, reason in (("2=1 3=2", "initial rung"), ("4=0", "sent_rungs"),
                             ("4=1 4=2", "sent_rungs"), ("4", "sent_rungs")):
            with self.subTest(sent=sent):
                self.out = self.a.with_name("out-" + sent.replace(" ", "-"))
                rows[0]["sent_rungs"] = sent
                write(path, rows)
                self.compare(reason)
        self.out = self.a.with_name("valid")
        rows[0]["sent_rungs"] = "3=2 4=1"
        write(path, rows)
        self.compare()

    def test_each_auto_start_belongs_to_its_seed(self):
        for folder in (self.a, self.b):
            # An auto arm names no starting rung, so no raw rate.
            write(folder / "summary.csv",
                  [dict(r, initial_rung="auto", raw_bps="") for r in audited(folder)])
            calls = read(folder / "calls.csv")
            for call in calls:
                pick = "4" if int(call["seed"]) % 2 else "3"
                first = pick if call["sent_rungs"] else ""
                if not first and pick == "3":  # connected, then timed out before DATA
                    call["connect_s"] = "0.5"
                call.update(picked_rung=pick if call["connect_s"] else "",
                            first_sent_rung=first, sent_rungs="3=2 4=1" if first else "")
            write(folder / "calls.csv", calls)
        path = self.b / "calls.csv"
        calls = read(path)[::-1]  # both arms connected at 4 on this first seed
        for pick, first, problem in (("3", "4", "first DATA rung"), ("4", "3", "first DATA rung"),
                                     ("", "4", "missing picked_rung"),
                                     ("0", "4", "invalid picked_rung"),
                                     ("32", "4", "invalid picked_rung"),
                                     ("4", "", "missing first_sent_rung"),
                                     ("3", "3", "different picks")):
            with self.subTest(pick=pick, first=first):
                write(path, [dict(calls[0], picked_rung=pick, first_sent_rung=first), *calls[1:]])
                self.compare(problem)
        write(path, [r if r["connect_s"] else dict(r, picked_rung="3") for r in calls])
        self.compare("pick without a connection")
        write(path, calls)
        self.compare()
        # A raw rate on an auto arm is refused: it would name one starting rung.
        rows = read(self.a / "summary.csv")
        rows[0]["raw_bps"] = "1229"
        write(self.a / "summary.csv", rows)
        self.out = self.a.with_name("raw")
        self.compare("raw_bps")

    def test_a_fixed_start_must_match_transmission_order_without_a_pick(self):
        path = self.b / "calls.csv"
        rows = [dict(r, picked_rung="", first_sent_rung="4" if r["sent_rungs"] else "")
                for r in read(path)]
        write(path, [dict(rows[0], picked_rung="4"), *rows[1:]])
        self.compare("unexpected picked_rung")
        write(path, [dict(rows[0], first_sent_rung="3", sent_rungs="3=1 4=2"), *rows[1:]])
        self.compare("first DATA rung")

    def test_calls_must_belong_to_their_own_arm(self):
        # The same cell index, geometry and seed block make either table plausible.
        self.a, self.b = (self.a.with_name(name) for name in ("hold", "commands"))
        fixture(self.a, "hold", ((3, "ab"),))
        fixture(self.b, "commands", ((3, "ab"),))
        left, right = self.a / "calls.csv", self.b / "calls.csv"
        a, b = read(left), read(right)
        for name, hold, commands in (("swap", b, a), ("copy", a, a),
                                     ("one", a, [a[-1], *b[1:]])):
            with self.subTest(name=name):
                self.out = left.parent / name
                write(left, hold)
                write(right, commands)
                self.compare("wrong call arm")

    def test_each_row_requires_its_own_policy_and_arm(self):
        path = self.a / "calls.csv"
        original = read(path)
        for key, wrong in (("policy", "scripted 1:5"), ("arm", "commands")):
            for index, value in enumerate(("", wrong, None)):
                with self.subTest(key=key, value=value):
                    self.out = self.a / f"out-{key}-{index}"
                    data = [row.copy() for row in original]
                    if value is None:
                        data = [{k: v for k, v in row.items() if k != key} for row in data]
                    else:
                        data[-1][key] = value
                    write(path, data)
                    self.compare(f"wrong call {key}")

    def test_connection_must_precede_the_verdict(self):
        path = self.b / "calls.csv"
        calls = read(path)
        for value in ("", "nan", "-1", "129"):
            with self.subTest(connect_s=value):
                self.out = path.parent / f"out-{value}"
                write(path, [dict(calls[0], connect_s=value), *calls[1:]])
                self.compare("connect_s")
        # An endpoint is valid even if the connected call ultimately failed; a delivered call's
        # connection and transfer may fill it exactly.
        def boundary(row):
            span = float(row["transfer_s"]) if row["transfer_s"] else 0.0
            return dict(row, connect_s=float(row["elapsed_s"]) - span)
        write(path, [boundary(r) for r in calls])
        self.out = self.b / "boundary"
        self.compare()

    def test_the_transfer_ends_before_the_call(self):
        # Each field alone was range-checked, so connected at 1 s with a 20 s transfer passed in a
        # 20 s call.
        path = self.b / "calls.csv"
        calls = read(path)
        at = next(i for i, row in enumerate(calls) if row["delivered_bytes"] != "0")
        seconds = float(calls[at]["elapsed_s"])
        span = float(calls[at]["transfer_s"])
        for connect, error in ((seconds - span, None), (seconds - span + 0.01, "transfer ends")):
            with self.subTest(connect=connect):
                self.out = path.parent / f"out-{connect}"
                write(path, calls[:at] + [dict(calls[at], connect_s=connect)] + calls[at + 1:])
                self.compare(error)
        write(path, calls)

    def test_script_or_constant_needs_an_explicit_none_trace(self):
        path = self.b / "calls.csv"
        data = read(path)
        for value in (None, "", "0:0 1:2"):
            with self.subTest(value=value):
                changed = [dict(row, level_trace=value) for row in data]
                if value is None:
                    for row in changed:
                        del row["level_trace"]
                write(path, changed)
                self.compare("level_trace")

    def test_per_seed_traces_must_match_and_cover_the_timeout(self):
        for arm in (self.a, self.b):
            for name in ("summary.csv", "calls.csv"):
                data = read(arm / name)
                for row in data:
                    row["level_ab"] = row["level_ba"] = "slow-fade 3:60"
                    if name == "summary.csv":
                        row["timeout_samples"] = 96001  # needs the third second too
                    else:
                        row.update(level_trace="0:2 1:3 2:4 3:5", elapsed_s=2,
                                   transfer_s=1 if row["transfer_s"] else "")
                write(arm / name, data)
        path = self.b / "calls.csv"
        data = read(path)
        for trace, error in (("", "missing"), ("0:2 1:3 2:4", "duration"),
                             ("0:2 1:3 1:4 3:5", "knot"), ("0:2 1:3 2:4 3:nan", "knot"),
                             ("0:2 1:3 2:4 3:6", "different slow-fade trace")):
            with self.subTest(trace=trace):
                write(path, [dict(data[0], level_trace=trace)] + data[1:])
                self.compare(error)
        write(path, data)
        self.compare()

    def test_two_hour_trace_fits_the_reader(self):
        seconds = 7200
        trace = " ".join(f"{i}:0.1234567890123456" for i in range(seconds + 1))
        self.assertGreater(len(trace), 131072)  # CPython's default field limit
        for arm in (self.a, self.b):
            for name in ("summary.csv", "calls.csv"):
                data = read(arm / name)
                for row in data:
                    row["level_ab"] = row["level_ba"] = "slow-fade 3:60"
                    if name == "summary.csv":
                        row["timeout_samples"] = 48000 * seconds
                    else:
                        row["level_trace"] = trace
                write(arm / name, data)
        self.compare()

    def test_call_geometry_must_match_its_summary(self):
        for arm in (self.a, self.b):
            path = arm / "calls.csv"
            original = read(path)
            for geometry in ("narrow", "", None):
                calls = [row.copy() for row in original]
                if geometry is None:
                    for row in calls:
                        del row["geometry"]
                else:
                    calls[-1]["geometry"] = geometry
                with self.subTest(arm=arm.name, geometry=geometry):
                    self.out = arm / f"out-{geometry}"
                    write(path, calls)
                    self.compare("wrong call geometry")
            write(path, original)

    def test_geometry_must_match_across_arms(self):
        for name in ("summary.csv", "calls.csv"):
            path = self.b / name
            data = read(path)
            for row in data:
                row["geometry"] = "narrow"
            write(path, data)
        self.compare("different geometry")

    def test_each_direction_is_its_own_cell(self):
        # One SNR both ways, A sending in one cell and B in the other: two pairs of nine.
        self.a, self.b = (self.a.with_name("ab_" + arm) for arm in ("hold", "commands"))
        fixture(self.a, "hold", ((3, "ab"), (3, "ba")))
        fixture(self.b, "commands", ((3, "ab"), (3, "ba")))
        self.compare()
        pairs = read(self.out / "pairs.csv")
        self.assertEqual([row["direction"] for row in pairs], ["ab"] * 9 + ["ba"] * 9)
        self.assertEqual({float(row["snr_db"]) for row in pairs}, {3})
        ab, ba = read(self.out / "summary.csv")
        self.assertEqual((ab["direction"], ba["direction"]), ("ab", "ba"))
        self.assertAlmostEqual(float(ab["mean_delta_bps"]), 255 / 9)
        self.assertEqual(float(ba["mean_delta_bps"]), 0)

    def test_every_seed_needs_clean_evidence_in_both_arms(self):
        left = audited(self.a)
        self.compare("cannot mix preview")
        right = audited(self.b)
        for folder, summary in ((self.a, left), (self.b, right)):
            for key in ("false_ack", "capacity", "shannon", "both_keyed", "late_key", "tiling"):
                problem = {f"audit_{key}_failures": 1}
                write(folder / "summary.csv", [summary[0], dict(summary[1], **problem)])
                self.compare("failed air audit")
            write(folder / "summary.csv", summary)
        self.compare()
        for table in ("summary.csv", "pairs.csv"):
            self.assertTrue(all(row["audit"] == "clean" for row in read(self.out / table)))

    def test_incomplete_or_inconsistent_audits_cannot_be_scored(self):
        audited(self.a)
        data = audited(self.b)
        for field, value, error in (("audit_calls", 8, "every seed"),
                                    ("audit_invalid", 1, "invalid air audit"),
                                    ("audit_late_key_failures", "", "missing or invalid"),
                                    ("audit_listen_samples", -1, "missing or invalid"),
                                    ("audit_both_keyed_samples", 1, "both stations keyed"),
                                    ("audit_dead_samples", 1, "wrong audit airtime")):
            write(self.b / "summary.csv", [dict(data[0], **{field: value}), data[1]])
            self.compare(error)
        for row in data:
            del row["audit_false_ack_failures"]
        write(self.b / "summary.csv", data)
        self.compare("missing or invalid")

    def test_duplicate_columns_cannot_hide_a_failure(self):
        audited(self.a)
        audited(self.b)
        path = self.b / "summary.csv"
        header, *body = path.read_text(encoding="utf-8").splitlines()
        path.write_text(header + ",audit_invalid\n" + "".join(r + ",0\n" for r in body),
                        encoding="utf-8")
        self.compare("duplicate column")

    def test_a_partial_sample_belongs_to_each_call(self):
        for arm in (self.a, self.b):
            path = arm / "calls.csv"
            calls = read(path)
            for call in calls:
                call["elapsed_s"] = float(call["elapsed_s"]) + 0.25 / 48000
            write(path, calls)
            audited(arm)
        self.compare()

    def test_conversion_cannot_create_or_lose_a_sample(self):
        # Multiplication rounds the first endpoint up and the second back down.
        for arm, seconds, samples in ((self.a, 48003 / 48000, 48003),
                                      (self.b, math.nextafter(65543 / 48000, math.inf), 65544)):
            path = arm / "calls.csv"
            # Shortening the calls shortens their transfers with them.
            write(path, [dict(call, elapsed_s=seconds,
                              transfer_s=seconds / 2 if call["transfer_s"] else "")
                         for call in read(path)])
            summary = audited(arm)
            for row in summary:
                row["audit_listen_samples"] = int(row["seeds"]) * samples
            write(arm / "summary.csv", summary)
        self.compare()

    def test_mismatched_radio(self):
        path = self.b / "summary.csv"
        data = read(path)
        data[0]["clock_ppm"] = "100"
        write(path, data)
        self.compare("different clock_ppm")


if __name__ == "__main__":
    sys.path.insert(0, str(PROGRAM.resolve().parent))
    from test_paired_deadlines import PairedDeadlines  # noqa: F401
    unittest.main()
