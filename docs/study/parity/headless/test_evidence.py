import csv
from dataclasses import replace
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import evidence
from test_v1_evidence import files, frame, level


CASE = evidence.Case("file", 100, 21, "wide", "good", 5, 0, "none", "slowest", evidence.HZ)
HEADER = ("generation,kind,bytes,seed,band,fading,snr_db,dial_hz,if_filter,costs,limit,caller_up,peer_up,"
          "caller_down,peer_down,confirmed,received,caller_failed,peer_failed,"
          "confirmations,receipts,matches,elapsed,timeout,delivered,filter_outside_a,"
          "filter_outside_b,first_data").split(",")
ROW = dict(zip(HEADER, ("v1,file,100,21,wide,good,5,0,none,none,48000,20,25,-1,-1,"
                        "80,100,-1,-1,1,1,1,100,0,1,0,0,-1").split(",")))


def result(**changes):
    row = dict(ROW, **{k: str(v) for k, v in changes.items()})
    return evidence.check(row, "v1", CASE)


def empty_setup():
    row = dict.fromkeys(evidence.SETUP, "0")
    row.update({f"raw_bps_r{r}": "" for r in evidence.RUNGS})
    row.update(band="wide", costs="slowest", occupied_hz="2765.625",
               shannon_bps=str(evidence.AIR["wide"].shannon(5)))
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
                for mode in evidence.MODES[1:]:
                    overhead = header + (18 if mode in evidence.PREFIXED else 0)
                    row = dict(example(), kind=kind, setup=mode, members_r3="4",
                               capacity_bytes="200",
                               fallback=str(int(mode in evidence.FALLBACKS)))
                    call = replace(call, early=mode in evidence.EARLY)
                    for payload in (100, 75):
                        row["stream_bytes"] = str(payload + overhead)
                        self.assertEqual(evidence.setup(row, case, call).saved_bytes, 100 - payload)
                    for payload in (4, 101):
                        row["stream_bytes"] = str(payload + overhead)
                        with self.assertRaises(ValueError):
                            evidence.setup(row, case, call)
        with self.assertRaises(ValueError):
            replace(CASE, kind="other")

    def test_the_record_names_the_planned_if_filter(self):
        for text in ("100/2900", "300/2700/150", "100/2900/100/-3.5"):
            case = replace(CASE, if_filter=text)
            evidence.check(dict(ROW, if_filter=text), "v1", case)
            with self.assertRaises(ValueError):
                evidence.check(ROW, "v1", case)
        for text in ("300/2700/100/-3.5", "100.5/2900.5", "300/2700/10"):
            replace(CASE, if_filter=text)
        # A second spelling would be a second cell; the rest the simulator cannot design.
        for text in ("100/2900/100", "100/2900/100/0", "300/2700/150/0", "100.0/2900", "0100/2900",
                     "100/2900/100/-0", "2900/100", "100/150", "50/2900", "100/24000",
                     "100/2900/0", "300/2700/5", "300/2700/9", "100/2900/100/13", "", "100", "100,2900", "100/2900/", "ssb"):
            with self.subTest(text=text), self.assertRaises(ValueError):
                replace(CASE, if_filter=text)

    def test_the_records_name_the_planned_band(self):
        narrow = replace(CASE, band="narrow")
        evidence.check(dict(ROW, band="narrow"), "v1", narrow)
        for row, case in ((ROW, narrow), (dict(ROW, band="narrow"), CASE)):
            with self.assertRaisesRegex(ValueError, "scene"):
                evidence.check(row, "v1", case)
        with self.assertRaisesRegex(ValueError, "band"):
            replace(CASE, band="500")
        # Two bursts at QPSK R1/4, two members and one: 21 carriers, 2240-sample symbols.
        call = replace(result(), elapsed_s=30)
        air = evidence.AIR["narrow"]
        sent = dict(example(), band="narrow", first_sent_rung="4", bursts_r3="0", members_r3="0",
                    raw_bps_r3="", bursts_r4="2", members_r4="3", raw_bps_r4="225",
                    capacity_bytes="456", occupied_hz="492.1875", shannon_bps=str(air.shannon(5)))
        self.assertEqual(evidence.setup(sent, narrow, call).capacity, 456)
        for change in (dict(band="wide"), dict(members_r4="5", capacity_bytes="760"),
                       dict(picked_rung="3"), dict(occupied_hz="2765.625"),
                       dict(raw_bps_r4=str(evidence.AIR["wide"].raw[3])),
                       dict(shannon_bps=str(evidence.AIR["wide"].shannon(5))),
                       dict(bursts_r3="1", members_r3="1", raw_bps_r3="0", capacity_bytes="506")):
            with self.subTest(change=change), self.assertRaises(ValueError):
                evidence.setup(dict(sent, **change), narrow, call)
        for wrong in (sent, dict(sent, band="wide")):
            with self.assertRaises(ValueError):
                evidence.setup(wrong, CASE, call)
        self.assertEqual((air.raw[0], air.raw[1]), (35.15625, 70.3125))

    def test_a_burst_holds_its_rungs_window(self):
        windows = {"wide": (1, 3, 6) + (13,) * 10, "narrow": (1, 2, 0) + (2,) * 10}
        call = replace(result(), elapsed_s=1000)
        for band, most in windows.items():
            air, case = evidence.AIR[band], replace(CASE, kind="message", band=band)
            for r, members in zip(evidence.RUNGS, most):
                if not members:
                    continue
                row = dict(empty_setup(), seed="21", kind="message", bytes="100", band=band,
                           policy="provisional", setup="short", stream_bytes="50",
                           picked_rung=str(r), first_sent_rung=str(r),
                           occupied_hz=str(air.occupied_hz), shannon_bps=str(air.shannon(5)))
                row.update({f"bursts_r{r}": "1", f"raw_bps_r{r}": repr(air.raw[r - 1])})
                for n in (members, members + 1):
                    size = n * evidence.CAPACITY[r - 1]
                    row.update({f"members_r{r}": str(n), "capacity_bytes": str(size)})
                    with self.subTest(band=band, rung=r, members=n):
                        if n == members:
                            self.assertEqual(evidence.setup(row, case, call).capacity, size)
                        else:
                            with self.assertRaisesRegex(ValueError, "member count"):
                                evidence.setup(row, case, call)

    def test_a_first_burst_starts_the_transfer_before_the_connection(self):
        v2 = dict(ROW, generation="v2", costs="slowest", first_data="30", caller_up="100",
                  received="80", confirmed="100")
        call = evidence.check(v2, "v2", CASE)
        self.assertTrue(call.early and call.delivered)
        self.assertEqual((call.connect_s, call.transfer_s),
                         (30 / evidence.HZ, 70 / evidence.HZ))
        # DATA after the connection leaves the span at the connection.
        late = evidence.check(dict(v2, caller_up="20"), "v2", CASE)
        self.assertEqual((late.early, late.transfer_s), (False, 80 / evidence.HZ))
        for change in (dict(first_data="81"), dict(first_data="-1"), dict(first_data="-2"),
                       dict(first_data=str(CASE.limit + 1))):
            with self.subTest(change), self.assertRaises(ValueError):
                evidence.check(dict(v2, **change), "v2", CASE)
        with self.assertRaisesRegex(ValueError, "first DATA"):
            result(first_data=30)
        for mode, early in (("burst", False), ("short", True), ("full", True)):
            with self.subTest(mode=mode), self.assertRaisesRegex(ValueError, "disagrees"):
                evidence.setup(dict(example(), setup=mode), CASE,
                               replace(result(), elapsed_s=20, early=early))
        # Frame 4 after a first burst: the answerer read none of it, so its member carries nothing.
        rate = dict(raw_bps_r3="", raw_bps_r4=str(evidence.AIR["wide"].raw[3]))
        again = dict(example(), setup="burst-short", stream_bytes="126", first_sent_rung="4",
                     bursts_r3="0", members_r3="0", bursts_r4="2", members_r4="2",
                     capacity_bytes="304", **rate)
        for confirmed in (True, False):
            early = replace(result(), elapsed_s=20, early=True, delivered=confirmed)
            self.assertEqual(evidence.setup(again, CASE, early).mode, "burst-short")
            for change in (dict(bursts_r4="1", members_r4="1", capacity_bytes="152"),
                           dict(bursts_r4="1", members_r4="1", bursts_r1="1", members_r1="1",
                                raw_bps_r1=str(evidence.AIR["wide"].raw[0]), capacity_bytes="202"),
                           dict(bursts_r4="1"),  # both members in the burst nobody read
                           dict(bursts_r4="1", bursts_r1="1", members_r1="1",
                                raw_bps_r1=str(evidence.AIR["wide"].raw[0]), capacity_bytes="354")):
                with self.subTest(change), self.assertRaisesRegex(ValueError, "exceeds completed"):
                    evidence.setup(dict(again, **change), CASE, early)
            # Of 18 members in two bursts the unread one had at least two.
            larger = dict(again, bytes="2400", members_r4="18", capacity_bytes="2736",
                          stream_bytes="2446")
            with self.assertRaisesRegex(ValueError, "exceeds completed"):
                evidence.setup(larger, replace(CASE, size=2400), early)
        # Bursts nobody answered: turns, but no connection and no stream.
        lost = replace(result(), elapsed_s=20, connect_s=None, early=True, received=False,
                       delivered=False)
        sent = dict(example(), setup="none", picked_rung="0", stream_bytes="0")
        self.assertIsNone(evidence.setup(sent, CASE, lost).saved_bytes)
        with self.assertRaisesRegex(ValueError, "without a connected caller"):
            evidence.setup(sent, CASE, replace(lost, early=False))
        for rung in ("14", "13"):  # no rung, and one with no turn
            with self.subTest(rung=rung), self.assertRaisesRegex(ValueError, "first DATA"):
                evidence.setup(dict(sent, first_sent_rung=rung), CASE, lost)

    def test_the_record_names_the_planned_costs(self):
        call = replace(result(), elapsed_s=20)
        free = replace(CASE, costs="free")
        evidence.setup(dict(example(), costs="free"), free, call)
        for costs, case in (("free", CASE), ("slowest", free), ("", CASE)):
            with self.assertRaisesRegex(ValueError, "wrong station costs"):
                evidence.setup(dict(example(), costs=costs), case, call)
        with self.assertRaises(ValueError):
            replace(CASE, costs="fast")

    def test_a_call_record_from_another_profile_is_refused(self):
        row = dict(ROW, generation="v2", confirmed="100", received="80", costs="slowest")
        free = replace(CASE, costs="free")
        evidence.check(row, "v2", CASE)
        evidence.check(dict(row, costs="free"), "v2", free)
        for generation, costs, case in (("v2", "slowest", free), ("v2", "free", CASE),
                                        ("v2", "none", CASE), ("v1", "slowest", CASE)):
            with self.subTest(generation=generation, costs=costs):
                with self.assertRaisesRegex(ValueError, "costs in the call record"):
                    evidence.check(dict(row, generation=generation, costs=costs), generation, case)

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
                     shannon_bps=str(evidence.AIR["wide"].shannon(-12)))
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
        lost = evidence.Result(False, True, 1.0, None, None, None, 0.0, received=False)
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

    def test_v1_receipt_needs_caller_setup_even_without_confirmation(self):
        # The scripted caller submits content only after connecting.
        with self.assertRaisesRegex(ValueError, "caller setup"):
            result(caller_up=51, received=50, elapsed=80)
        missing = dict(confirmed=-1, confirmations=0, timeout=1, delivered=0, elapsed=48000)
        for up in (-1, 101):
            with self.subTest(up=up), self.assertRaisesRegex(ValueError, "caller setup"):
                result(caller_up=up, **missing)
        # The v1 application can receive its copy after the sender confirms.
        self.assertTrue(result(confirmed=99, received=100).delivered)
        self.assertTrue(result(caller_up=99, **missing).received)
        # Late reports still need valid ordering, but earn no receipt.
        ahead = dict(missing, received=48001, matches=0)
        self.assertFalse(result(**ahead).received)
        with self.assertRaisesRegex(ValueError, "caller setup"):
            result(caller_up=48002, **ahead)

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

    def test_a_receipt_rules_out_a_false_answer_even_when_the_final_ack_is_lost(self):
        case = replace(CASE, band="narrow", limit=480000)
        lost = dict(ROW, band="narrow", limit="480000", confirmed="-1", confirmations="0",
                    timeout="1", delivered="0", elapsed="480000")
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            files(root, [level()], [frame()])  # the caller's DATA, in a wideband session

            def pair(**changes):
                with (root / "call.csv").open("w", encoding="utf-8", newline="") as out:
                    csv.writer(out).writerows([HEADER, dict(lost, **changes).values()])
                evidence.read_pair(root, root / "v2", case)

            with self.assertRaisesRegex(ValueError, "a receipt in another band's mode"):
                pair(received="200000")
            # With nothing received v1's evidence stands, and the reader goes on to v2's.
            with self.assertRaises(FileNotFoundError):
                pair(peer_up="-1", received="-1", receipts="0", matches="0")

    def test_v2_receipt_needs_data_even_when_the_final_ack_is_lost(self):
        hz = evidence.HZ
        case = replace(CASE, fading="awgn", snr_db=-12, limit=120 * hz)
        # A named 100-byte raw file after fallback needs 128 stream bytes.
        # Each R1 burst carries at most 50 bytes in its sole member.
        setup = dict(empty_setup(), seed="21", kind="file", bytes="100", policy="provisional",
                     setup="fallback", fallback="1", stream_bytes="128", picked_rung="1",
                     first_sent_rung="1", raw_bps_r1="46.875",
                     shannon_bps=str(evidence.AIR["wide"].shannon(-12)))
        timeout = dict(ROW, generation="v2", fading="awgn", snr_db="-12", costs="slowest",
                       limit=str(case.limit),
                       caller_up=str(50 * hz), peer_up=str(49 * hz), received=str(119 * hz),
                       confirmed="-1", confirmations="0", timeout="1", delivered="0",
                       elapsed=str(case.limit))

        def read(row, bursts):
            call = evidence.check(row, "v2", case)
            sent = dict(setup, bursts_r1=str(bursts), members_r1=str(bursts),
                        capacity_bytes=str(bursts * 50))
            if not bursts:
                sent.update(first_sent_rung="0", raw_bps_r1="")
            evidence.setup(sent, case, call)
            return call

        lost = read(timeout, 3)
        self.assertTrue(lost.received and lost.timeout)
        self.assertEqual((lost.delivered, lost.dial_bps), (False, 0))
        self.assertIsNone(lost.transfer_bps)
        with self.assertRaisesRegex(ValueError, "receipt without a DATA turn"):
            read(timeout, 0)
        with self.assertRaisesRegex(ValueError, "exceeds completed DATA"):
            read(timeout, 2)
        for up in (-1, 119 * hz + 1):
            with self.subTest(up=up), self.assertRaisesRegex(ValueError, "caller setup"):
                read(dict(timeout, caller_up=str(up)), 3)
        # A later receipt cannot back a confirmation one sample after setup.
        early = dict(timeout, confirmed=str(50 * hz + 1), confirmations="1",
                     timeout="0", delivered="1", elapsed=timeout["received"])
        with self.assertRaisesRegex(ValueError, "early v2 confirmation"):
            read(early, 3)
        at_limit = dict(early, confirmed=str(case.limit), elapsed=str(case.limit))
        self.assertTrue(read(at_limit, 3).delivered)
        late = dict(timeout, received=str(case.limit), confirmed=str(case.limit + 1),
                    confirmations="1")
        self.assertTrue(read(late, 3).timeout)
        with self.assertRaisesRegex(ValueError, "exceeds completed DATA"):
            read(late, 2)
        # A receipt only in the lookahead need not have a completed turn by the limit.
        ahead = dict(timeout, received=str(case.limit + 1), matches="0")
        self.assertFalse(read(ahead, 0).received)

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
                        dict(dial_hz="nan"), dict(if_filter="100/2900"), dict(bytes=99), dict(snr_db="inf")):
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
