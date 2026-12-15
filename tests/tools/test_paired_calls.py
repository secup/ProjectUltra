"""End-to-end paired estimates from short synthetic whole-call tables."""

import csv
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from check_call_pair import interval_total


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


def fixture(root, arm):
    root.mkdir()
    summary, calls = [], []
    # Different cell order and opposite seed order between arms.
    for cell, snr in enumerate((3, 12) if arm == "hold" else (12, 3)):
        summary.append(dict(arm=arm, policy="no_receiver_commands", channel="good",
                            trace="station_only", snr_db=snr, initial_rung=4, file_bytes=16,
                            geometry="wide", peak=0.5, clock_ppm=0, dial_hz=0, keying="ptt",
                            timeout_samples=9600000, occupied_hz=2765.625, raw_bps=1229,
                            shannon_bps=4596 if snr == 3 else 11575, first_seed=1001, seeds=9))
        for seed, seconds in enumerate(SECONDS, 1001):
            if snr == 3 and arm == "hold":
                seconds = 10  # All A calls in this cell fail.
            calls.append(dict(cell=cell, seed=seed, snr_db=snr, elapsed_s=seconds,
                              delivered_bytes=0 if seconds == 10 else 16))
    write(root / "summary.csv", summary)
    write(root / "calls.csv", calls if arm == "hold" else calls[::-1])


def traced_turn(turn, rung=4, request=0, missed=False, epoch=0):
    anchor = 1000 * turn
    fields = dict(sample=anchor + 150, station="A", event="data_sent", turn=turn,
                  call=2, ack_type="", ack_group="", ack_epoch="", ack_drive="",
                  rx_burst=turn, chirp_at="", rung="", epoch="", read_rung="",
                  ack_rung="", ack_mask="", disposition="", requested="", accepted="",
                  slots="", slot="", seq="", file_begin="", file_end="", decoded="", failed="")
    ack = dict(fields, ack_type="ack", ack_group=1, ack_epoch=epoch, ack_drive="hold",
               ack_mask=1, ack_rung=request)
    rows = [dict(fields, chirp_at=anchor, slots=1, rung=rung, epoch=epoch),
            dict(fields, event="member", slot=0, seq=turn),
            dict(fields, event="settled", station="B", call=1, chirp_at=anchor + 40,
                 read_rung=rung, rung=rung, epoch=epoch, sample=anchor + 200, decoded=1, failed=0),
            dict(ack, event="ack_sent", station="B", call=1, sample=anchor + 300),
            dict(fields if missed else ack, event="ack_disposition",
                 disposition="missed" if missed else "applied", sample=anchor + 400)]
    if request and not missed:
        rows.append(dict(fields, event="recut", requested=request, accepted=1, rung=request,
                         epoch=(epoch + 1) % 4, sample=anchor + 400))
    return rows


def with_traces(root):
    summary = read(root / "summary.csv")
    for i, row in enumerate(summary):
        row["trace"] = "call_trace"
        for seed in range(1001, 1010):
            write(root / f"{i}-{seed}.csv", traced_turn(1, rung=int(row["initial_rung"])))
    write(root / "summary.csv", summary)


class PairedCalls(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.a, self.b, self.out = [Path(temp.name) / name for name in ("a", "b", "out")]
        fixture(self.a, "hold")
        fixture(self.b, "commands")

    def compare(self, error=None, diagnostic=False, require_command=False):
        command = [sys.executable, "-I", "-B", PROGRAM, self.a, self.b, self.out]
        if require_command:
            command.append("--require-command")
        if diagnostic:
            command.append("--decisions")
        result = subprocess.run(command, capture_output=True, text=True, timeout=15)
        if error is None:
            self.assertEqual(result.returncode, 0, result.stderr)
        else:
            self.assertNotEqual(result.returncode, 0)
            self.assertIn(error, result.stderr)
            self.assertFalse(self.out.exists())

    def test_missing_gain_means_unity_and_counts_must_match_the_schema(self):
        path = self.b / "summary.csv"
        summary = read(path)
        write(path, [dict(r, rx_gain_db=-40) for r in summary])
        self.compare("clipped sample")
        calls = read(self.b / "calls.csv")
        for count in (-1, 9600001, 0):
            write(self.b / "calls.csv", [dict(c, a_clipped_samples=0, b_clipped_samples=count)
                                        for c in calls])
            self.compare("clipped sample" if count else "different rx_gain_db")
        write(path, [dict(r, rx_gain_db="nan") for r in summary])
        self.compare("rx_gain_db")
        write(path, [dict(r, rx_gain_db=0) for r in summary])
        self.compare()

    def check_broken_command_fields(self, path, command):
        unmatched, absent = "unmatched receiver command", "no applied command"
        for event, field, value, error in (
                ("ack_sent", "ack_rung", 0, absent), ("ack_sent", "sample", 1100, unmatched),
                ("ack_sent", "call", 9, unmatched), ("settled", "station", "A", unmatched),
                ("settled", "decoded", 0, "unsupported climb"),
                ("settled", "rung", "", "climb after lost descriptor"),
                ("settled", "epoch", 2, absent), ("recut", "sample", 1401, absent),
                ("ack_disposition", "ack_mask", 3, absent),
                ("ack_disposition", "disposition", "missed", absent),
                ("recut", "accepted", 0, absent), ("recut", "epoch", 2, absent),
                ("recut", "requested", 6, absent)):
            with self.subTest(event=event, field=field):
                broken = [row.copy() for row in command]
                next(row for row in broken if row["event"] == event)[field] = value
                write(path, broken)
                self.compare(error, require_command=True)

    def test_require_a_command_to_reach_the_next_transmission(self):
        for root in (self.a, self.b):
            with_traces(root)
        self.compare("wrong controller policies", require_command=True)
        summary = read(self.b / "summary.csv")
        for row in summary:
            row["policy"] = "ofdm_rate_commands"
        write(self.b / "summary.csv", summary)
        failure = "no applied command"
        self.compare(failure, require_command=True)
        first = traced_turn(1, request=5)
        second = traced_turn(2, rung=5, epoch=1)
        command = first + second
        hold = traced_turn(1) + traced_turn(2)
        write(self.a / "0-1001.csv", hold)
        path = self.b / "1-1001.csv"
        self.check_broken_command_fields(path, command)
        # All fields of B's word and A's move agree, but the ACK was
        # applied after the next chirp had already started on A's clock.
        late = traced_turn(1, request=5)
        for row in late:
            if row["event"] in ("ack_disposition", "recut"):
                row["sample"] = 2001
        write(path, traced_turn(1, request=6) + traced_turn(2, rung=6, epoch=1))
        self.compare("unsupported climb", require_command=True)
        for bad in (late + second,
                    [dict(row, epoch=0) if row["event"] == "recut" else row
                     for row in first] + traced_turn(2, rung=5)):
            write(path, bad)
            self.compare(failure, require_command=True)
        write(path, command[:len(first)])
        self.compare(failure, require_command=True)
        write(path, command)
        write(self.a / "0-1001.csv", traced_turn(1, request=5) + traced_turn(2))
        self.compare("command in hold arm", require_command=True)
        write(self.a / "0-1001.csv", hold)
        self.compare(require_command=True)

    def test_multi_rung_drop_can_wrap_the_epoch_without_a_decoded_member(self):
        for root in (self.a, self.b):
            summary = read(root / "summary.csv")
            for row in summary:
                row["initial_rung"] = 7
                if root == self.b:
                    row["policy"] = "ofdm_rate_commands"
            write(root / "summary.csv", summary)
            with_traces(root)
        hold = traced_turn(12, rung=7, epoch=3) + traced_turn(13, rung=7, epoch=3)
        commands = traced_turn(12, rung=7, epoch=3, request=4)
        closed = next(row for row in commands if row["event"] == "settled")
        closed.update(decoded=0, failed=1)
        write(self.a / "0-1001.csv", hold)
        write(self.b / "1-1001.csv", commands + traced_turn(13, rung=4, epoch=0))
        self.compare(require_command=True)

    def test_unheard_command_then_move_and_first_different_data(self):
        for root in (self.a, self.b):
            with_traces(root)
        # The same SNR has different cell indices in the two runs. A counter
        # difference alone must not report a different observation.
        hold = traced_turn(1, missed=True) + traced_turn(2) + traced_turn(3) + traced_turn(4)
        other = (traced_turn(1, request=5, missed=True) + traced_turn(2, request=5) +
                 traced_turn(3, rung=5) + traced_turn(4, rung=5, request=6))
        write(self.a / "0-1001.csv", hold)
        write(self.b / "1-1001.csv", other)
        write(self.b / "0-1002.csv", [dict(row, rx_burst=9) for row in traced_turn(1)])
        self.compare(diagnostic=True)
        diff = read(self.out / "decisions.csv")
        rows = [row for row in diff if row["change"] != "outcome_only"]
        self.assertEqual([row["arm"] for row in rows], ["hold", "commands"] * 3)
        self.assertEqual([row["turn"] for row in rows], list("112233"))
        self.assertEqual([row["log"] for row in rows], ["0-1001.csv", "1-1001.csv"] * 3)
        self.assertEqual(rows[1]["change"], "ack_sent")
        self.assertEqual(rows[1]["ack_sent_rung"], "5")
        self.assertEqual(rows[1]["ack_heard_rung"], "")
        self.assertEqual(rows[1]["disposition"], "missed")
        self.assertEqual(rows[3]["change"], "ack_sent ack_disposition recut")
        self.assertEqual(rows[3]["after_rung"], "5")
        self.assertEqual(rows[3]["accepted"], "1")
        self.assertEqual(rows[5]["change"], "data_sent")
        self.assertEqual(rows[5]["sent_rung"], "5")
        self.assertEqual([row["delivered_bytes"] for row in rows[-2:]], ["0", "16"])
        # Seed 1005 takes ten seconds and fails in both arms.
        self.assertEqual({row["seed"] for row in diff if row["change"] == "outcome_only"},
                         {str(i) for i in range(1002, 1010) if i != 1005})

    def test_split_on_timing_member_or_end_without_inventing_a_peer(self):
        for root in (self.a, self.b):
            with_traces(root)
        shifted = traced_turn(1)
        for row in shifted:
            row["sample"] += 1
            if row["chirp_at"] != "":
                row["chirp_at"] += 1
        write(self.b / "0-1001.csv", shifted)
        member = traced_turn(1)
        member[1]["seq"] = 99
        write(self.b / "0-1002.csv", member)
        write(self.b / "0-1003.csv", traced_turn(1) + traced_turn(2))
        self.compare(diagnostic=True)
        rows = [row for row in read(self.out / "decisions.csv") if float(row["snr_db"]) == 12]
        self.assertEqual([row["change"] for row in rows[1::2]],
                         ["data_sent member", "member", "data_sent member"])
        self.assertEqual(rows[-2]["turn"], "")
        self.assertEqual(rows[-1]["turn"], "2")

    def test_invalid_trace_fails_before_publication(self):
        self.compare("decisions require call traces", diagnostic=True)
        for root in (self.a, self.b):
            with_traces(root)
        path = self.a / "0-1001.csv"
        write(path, [dict(row, turn="") for row in traced_turn(1)])
        self.compare("missing sender turn", diagnostic=True)
        write(path, traced_turn(1)[:-1])
        self.compare("incomplete turn", diagnostic=True)
        write(path, traced_turn(1) * 2)
        self.compare("invalid DATA", diagnostic=True)
        path.unlink()
        self.compare("0-1001.csv", diagnostic=True)

    def test_lost_chirp_and_separate_byte_ledgers(self):
        for root in (self.a, self.b):
            with_traces(root)
        hold = traced_turn(1, missed=True)
        missed = [dict(row, rx_burst="") for row in hold if row["station"] == "A"]
        # A stray reception unrelated to either DATA turn.
        missed.append(dict(hold[2], turn="", rx_burst=8))
        heard = traced_turn(1)
        heard.append(dict(heard[2], event="covered", file_begin=0, file_end=3))
        for begin, end in ((0, 1), (2, 3)):
            heard.append(dict(heard[4], event="acknowledged", file_begin=begin, file_end=end))
        write(self.a / "0-1001.csv", missed)
        write(self.b / "1-1001.csv", heard)
        self.compare(diagnostic=True)
        a, b = read(self.out / "decisions.csv")[:2]
        self.assertEqual(a["rx_burst"], "")
        self.assertEqual(a["ack_sent_rung"], "")
        self.assertEqual(a["disposition"], "missed")
        self.assertEqual(b["change"], "settled covered ack_sent ack_disposition acknowledged")
        self.assertEqual(b["covered_ranges"], "[0,3)")
        self.assertEqual(b["acknowledged_ranges"], "[0,1) [2,3)")

    def test_matched_draws_and_failures(self):
        self.compare()
        first, second = read(self.out / "summary.csv")
        pairs = read(self.out / "pairs.csv")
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
        self.assertEqual((int(first["hold_failures"]), int(first["commands_failures"])), (9, 1))
        self.assertEqual(float(first["hold_failed_s"]), 90)
        self.assertEqual(float(first["commands_failed_s"]), 10)
        self.assertEqual(float(first["hold_pooled_bps"]), 0)
        self.assertAlmostEqual(float(first["commands_pooled_bps"]), 1024 / 265)
        self.assertAlmostEqual(float(first["pooled_delta_bps"]), 1024 / 265)
        for key in ("pooled_delta_bps", "pooled_low95", "pooled_high95"):
            self.assertEqual(float(second[key]), 0)

    def test_negative_deltas_when_b_loses_the_transfer(self):
        for src, arm in ((self.a, "commands"), (self.b, "hold")):
            data = read(src / "summary.csv")
            for row in data:
                row["arm"] = arm
            write(src / "summary.csv", data)
        self.a, self.b = self.b, self.a
        self.compare()
        _, row = read(self.out / "summary.csv")
        self.assertAlmostEqual(float(row["mean_delta_bps"]), -255 / 9)
        self.assertAlmostEqual(float(row["pooled_delta_bps"]), -1024 / 265)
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
                                ({"snr_db": 12}, "wrong cell"),
                                ({"seed": 1200}, "unexpected seed")):
            write(path, [dict(data[0], **changes)] + data[1:])
            self.compare(reason)

    def test_mismatched_radio(self):
        path = self.b / "summary.csv"
        data = read(path)
        data[0]["clock_ppm"] = "100"
        write(path, data)
        self.compare("different clock_ppm")


class FileCredit(unittest.TestCase):
    @staticmethod
    def ack(turn, offset, length, begin="", end=""):
        return dict(station="A", event="acknowledged", turn=str(turn), sample=str(turn * 100),
                    offset=str(offset), length=str(length),
                    file_begin=str(begin), file_end=str(end))

    def test_seed_1071_late_hole_and_same_total_swap(self):
        # First two turns at rung 5. B holds back blocks 2 and 3 until
        # block 1 arrives, even though A already has their selective ACK.
        def blocks(turn, indices):
            return [self.ack(turn, i * 314, 314, max(0, i * 314 - 8), (i + 1) * 314 - 8)
                    for i in indices]

        def credit(rows):
            return sum(int(e["file_end"]) - int(e["file_begin"]) for e in rows)

        first = blocks(1, [0, 2, 3, 6, 7, 8, 9, 10, 11, 12])
        second = blocks(2, [1, 4, 13])
        receiver = [dict(e, station="B", event="covered")
                    for e in blocks(1, [0]) + blocks(2, [1, 2, 3, 4])]
        self.assertEqual((credit(first), credit(second)), (3132, 942))
        self.assertEqual((credit(receiver[:1]), credit(receiver[1:])), (306, 1256))
        events = first + second + receiver
        self.assertEqual(interval_total(events, "acknowledged", 65536), 4074)
        self.assertEqual(interval_total(events, "covered", 65536), 1562)
        for key in ("file_begin", "file_end"):
            first[0][key], second[0][key] = second[0][key], first[0][key]
        self.assertEqual((credit(first), credit(second)), (3140, 934))
        with self.assertRaisesRegex(ValueError, "wrong acknowledged file interval"):
            interval_total(events, "acknowledged", 65536)

    def test_split_across_holes_then_repeat_and_cover_independently(self):
        prior = [self.ack(1, 0, 8), self.ack(1, 14, 1, 6, 7), self.ack(1, 10, 2, 2, 4)]
        parts = [self.ack(2, 4, 12, lo, hi) for lo, hi in ((0, 2), (4, 6), (7, 8))]
        repeat = self.ack(2, 4, 12)
        covered = dict(self.ack(3, 4, 9, 0, 5), station="B", event="covered")
        events = prior + parts + [repeat, covered]
        self.assertEqual(interval_total(events, "acknowledged", 8), 8)
        self.assertEqual(interval_total(events, "covered", 8), 5)
        for bad in (parts[:-1], parts[::-1], [repeat], parts + [parts[0]],
                    parts[:2] + [dict(parts[2], turn="3")],
                    parts[:2] + [dict(parts[2], offset="15", length="1")]):
            with self.subTest(parts=bad), self.assertRaises(ValueError):
                interval_total(prior + bad, "acknowledged", 8)

    def test_reject_missing_or_impossible_stream_evidence(self):
        valid = self.ack(1, 8, 1, 0, 1)
        missing = valid.copy()
        del missing["offset"], missing["length"]
        for bad in (missing, dict(valid, length=""), dict(valid, station="B"),
                    self.ack(1, -1, 10, 0, 1), self.ack(1, 0, 0), self.ack(1, 8, 2, 0, 1),
                    self.ack(1, 0, 8, 0, 1), self.ack(1, 8, 1), self.ack(1, 8, 1, 0)):
            with self.subTest(row=bad), self.assertRaises(ValueError):
                interval_total([bad], "acknowledged", 1)


if __name__ == "__main__":
    unittest.main()
