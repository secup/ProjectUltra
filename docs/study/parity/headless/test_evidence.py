import csv
from dataclasses import replace
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import evidence


CASE = evidence.Case("file", 100, 21, "good", 5, 0, evidence.HZ)
HEADER = ("generation,kind,bytes,seed,fading,snr_db,dial_hz,limit,caller_up,peer_up,"
          "caller_down,peer_down,confirmed,received,caller_failed,peer_failed,"
          "confirmations,receipts,matches,elapsed,timeout,delivered,filter_outside_a,"
          "filter_outside_b").split(",")
ROW = dict(zip(HEADER, ("v1,file,100,21,good,5,0,48000,20,25,-1,-1,"
                        "80,100,-1,-1,1,1,1,100,0,1,0,0").split(",")))


def result(**changes):
    row = dict(ROW, **{k: str(v) for k, v in changes.items()})
    return evidence.check(row, "v1", CASE)


def empty_setup():
    row = dict.fromkeys(evidence.SETUP, "0")
    row.update({f"raw_bps_r{r}": "" for r in evidence.RUNGS})
    row.update(occupied_hz="2765.625", shannon_bps=str(evidence.shannon(5)))
    return row


def example():
    return dict(empty_setup(), seed="21", kind="file", bytes="100", policy="provisional",
                setup="short", stream_bytes="146", picked_rung="5", first_sent_rung="3",
                bursts_r3="2", members_r3="3", capacity_bytes="150",
                raw_bps_r3=str(480 * evidence.HZ / (121 * 1024)))


class EvidenceTest(unittest.TestCase):
    def test_profile_limits_and_headers(self):
        call = replace(result(), elapsed_s=20)
        for kind, limit, header in (("message", 256, 8), ("status", 256, 8),
                                    ("file", 2**24 - 28, 28), ("log", 2**24 - 28, 28)):
            with self.subTest(kind=kind):
                case = replace(CASE, kind=kind)
                replace(case, size=limit)
                for size in (0, limit + 1):
                    with self.assertRaises(ValueError):
                        replace(case, size=size)
                for mode in ("short", "full", "fallback"):
                    overhead = header + (18 if mode == "short" else 0)
                    row = dict(example(), kind=kind, setup=mode, fallback=str(int(mode == "fallback")))
                    for payload in (100, 75):
                        row["stream_bytes"] = str(payload + overhead)
                        self.assertEqual(evidence.setup(row, case, call).saved_bytes, 100 - payload)
                    for payload in (4, 101):
                        row["stream_bytes"] = str(payload + overhead)
                        with self.assertRaises(ValueError):
                            evidence.setup(row, case, call)
        with self.assertRaises(ValueError):
            replace(CASE, kind="other")

    def test_a_profile_cannot_stand_in_for_another(self):
        call = replace(result(), elapsed_s=20)
        for old, new in (("file", "log"), ("message", "status")):
            case = replace(CASE, kind=new)
            with self.assertRaisesRegex(ValueError, "mismatched setup"):
                evidence.setup(dict(example(), kind=old), case, call)
            with self.assertRaisesRegex(ValueError, "scene"):
                evidence.check(dict(ROW, kind=old), "v1", case)

    def test_named_payload_and_actual_rungs(self):
        row = example()
        call = replace(result(), elapsed_s=20)
        info = evidence.setup(row, CASE, call)
        self.assertEqual((info.picked, info.first_sent, sum(info.bursts)), (5, 3, 2))
        self.assertEqual((info.capacity, sum(info.members)), (150, 3))
        for changes in (dict(picked_rung="0"), dict(bursts_r3="0"), dict(first_sent_rung="11"),
                        dict(fallback="1"), dict(stream_bytes="147"), dict(stream_bytes="46"),
                        dict(kind="message"), dict(seed="99"), dict(policy="fixed")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                evidence.setup(dict(row, **changes), CASE, call)
        row.update(setup="fallback", fallback="1", stream_bytes="128")
        self.assertTrue(evidence.setup(row, CASE, call).fallback)

    def test_completed_capacity_and_both_clocks(self):
        call = replace(result(), elapsed_s=20)
        for change in (dict(occupied_hz="3000"), dict(shannon_bps="inf"),
                       dict(shannon_bps="3000"), dict(raw_bps_r3="nan"),
                       dict(raw_bps_r4="1230"), dict(members_r3="1"),
                       dict(capacity_bytes="151"), dict(members_r3="2", capacity_bytes="100")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                evidence.setup(dict(example(), **change), CASE, call)
        # Insufficient air time to deliver the 146-byte stream at R3.
        with self.assertRaises(ValueError):
            evidence.setup(example(), CASE, result())
        low = replace(CASE, snr_db=-12)
        mixed = dict(example(), bursts_r4="1", members_r4="1", capacity_bytes="302",
                     raw_bps_r4=str(59 * 0.5 * 48000 / 1152),
                     shannon_bps=str(evidence.shannon(-12)))
        self.assertEqual(evidence.setup(mixed, low, call).capacity, 302)
        with self.assertRaises(ValueError):
            evidence.setup(mixed, low, replace(call, elapsed_s=2))

    def test_only_encoded_bytes_count_toward_physical_rate(self):
        # A highly compressible file can exceed the raw application rate.
        compressed = replace(CASE, size=1000, limit=20 * evidence.HZ)
        call = replace(result(), elapsed_s=15, dial_bps=8000 / 15)
        info = evidence.setup(dict(example(), bytes="1000"), compressed, call)
        self.assertGreater(call.dial_bps, info.raw_bps[2])
        self.assertEqual(info.stream_bytes, 146)

    def test_unanswered_fallback_may_not_claim_a_rung(self):
        row = empty_setup()
        row.update(seed="21", kind="file", bytes="100", policy="provisional", setup="none",
                   fallback="1")
        lost = evidence.Result(False, True, 1.0, None, None, None, 0.0)
        self.assertTrue(evidence.setup(row, CASE, lost).fallback)
        with self.assertRaises(ValueError):
            evidence.setup(dict(row, picked_rung="3"), CASE, lost)

    def test_distinct_clocks(self):
        verdict = result()
        self.assertEqual(verdict.connect_s, 20 / 48000)
        self.assertEqual(verdict.transfer_s, 60 / 48000)
        self.assertEqual(verdict.elapsed_s, 100 / 48000)
        self.assertEqual(verdict.dial_bps, 384000)
        self.assertEqual(verdict.transfer_bps, 640000)
        self.assertEqual(result(confirmed=48000, elapsed=48000).elapsed_s, 1.0)
        self.assertTrue(result(caller_down=19).delivered)

    def test_failed_dial(self):
        lost = result(caller_up=-1, peer_up=-1, confirmed=-1, received=-1, confirmations=0,
                      receipts=0, matches=0, caller_failed=123, elapsed=123, delivered=0)
        self.assertFalse(lost.timeout)
        self.assertEqual(lost.dial_bps, 0)
        self.assertEqual(lost.elapsed_s, 123 / 48000)
        self.assertIsNone(lost.transfer_bps)
        self.assertIsNone(lost.connect_s)

    def test_late_confirmation_or_lost_ack(self):
        for stamp in (-1, 48001):
            late = result(confirmed=stamp, confirmations=int(stamp >= 0), timeout=1,
                          elapsed=48000, delivered=0)
            self.assertEqual(late.dial_bps, 0)
            self.assertTrue(late.timeout)
            self.assertIsNone(late.transfer_s)

    def test_unresolved_peer_charges_cutoff(self):
        failed = dict(confirmed=-1, received=-1, confirmations=0, receipts=0, matches=0,
                      caller_failed=200, delivered=0)
        self.assertTrue(result(**failed, timeout=1, elapsed=48000).timeout)
        self.assertFalse(result(**failed, peer_down=230, elapsed=230).timeout)

    def test_inconsistent_evidence(self):
        for changes in (dict(caller_down=30), dict(peer_down=50), dict(caller_failed=80),
                        dict(confirmed=20), dict(received=-1, receipts=0, matches=0),
                        dict(received=48001, matches=0), dict(confirmations=2), dict(receipts=0),
                        dict(elapsed=80), dict(delivered=0), dict(timeout=1), dict(matches=0),
                        dict(generation="v2"), dict(seed=20), dict(filter_outside_a=48001),
                        dict(dial_hz="nan"), dict(bytes=99), dict(snr_db="inf")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                result(**changes)

    def test_exactly_one_final_record(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            with (root / "call.csv").open("w", newline="", encoding="utf-8") as out:
                writer = csv.writer(out)
                writer.writerow(HEADER)
                writer.writerow(ROW.values())
            self.assertTrue(evidence.read(root, "v1", CASE).delivered)
            marker = root / "call.partial"
            marker.touch()
            with self.assertRaises(ValueError):
                evidence.read(root, "v1", CASE)
            marker.unlink()
            with (root / "call.csv").open("a", newline="", encoding="utf-8") as out:
                csv.writer(out).writerow(ROW.values())
            with self.assertRaises(ValueError):
                evidence.read(root, "v1", CASE)


if __name__ == "__main__":
    unittest.main()
