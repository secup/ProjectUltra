"""Check B's own requests through the end of a call after the paired DATA split."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
from paired_calls import commanded_split, read_turns, report
from test_compare_receivers import fixture
from test_paired_calls import read, traced_turn, write


def transmitted(root, turns, seed=1001):
    # Start with the header. The final member also carries any missed bytes.
    calls = read(root / "calls.csv")
    call = next(c for c in calls if c["seed"] == str(seed))
    end = int(call["elapsed_s"]) * 48000
    records = []
    sent = {}
    offset = 0
    for turn in turns:
        data, member, closed = turn[:3]
        sent[data["rung"]] = sent.get(data["rung"], 0) + 1
        member.update(offset=offset, length=24 - offset if turn is turns[-1] else 8)
        if closed["decoded"]:
            offset += member["length"]
        heard = dict(closed, event="decoded" if closed["decoded"] else "failed",
                     turn="", rx_burst="")
        verdict = "descriptor" if closed["rung"] else "descriptor_lost"
        records.extend([dict(heard, event=verdict, sample=closed["sample"] - 10), heard])
        records.extend(turn)
    last = turns[-1]
    ack = next(e for e in last if e["event"] == "ack_disposition")
    for turn in turns:
        _, member, closed = turn[:3]
        start, length = member["offset"], member["length"]
        if not closed["decoded"] or start + length <= 8:
            continue
        part = dict(offset=start, length=length, file_begin=max(0, start - 8),
                    file_end=start + length - 8)
        records.append(dict(closed, event="covered", **part))
        answer = next(e for e in turn if e["event"] == "ack_disposition")
        if answer["disposition"] == "missed":
            answer = ack
        records.append(dict(answer, event="acknowledged", **part))
    records.extend([dict(last[2], event="file_received", turn="", rx_burst=""),
                    dict(ack, event="file_sent", sample=end, turn="", rx_burst="")])
    for event in records:
        event.setdefault("offset", "")
        event.setdefault("length", "")
    write(root / f"0-{seed}.csv", records)
    call["sent_rungs"] = " ".join(f"{r}={sent[r]}" for r in sorted(sent))
    write(root / "calls.csv", calls)


class CommandSplit(unittest.TestCase):
    def split(self, hold, commands):
        with TemporaryDirectory() as tmp:
            a, b = (Path(tmp) / name for name in ("hold.csv", "commands.csv"))
            write(a, hold)
            write(b, commands)
            return commanded_split(read_turns(a, 0), read_turns(b, 0))

    def test_no_call_on_either_station_cannot_prove_a_command(self):
        hold = traced_turn(1) + traced_turn(2)
        commands = traced_turn(1, request=5) + traced_turn(2, rung=5, epoch=1)
        self.assertTrue(self.split(hold, commands))
        for station in ("A", "B"):
            with self.subTest(station=station):
                absent = [dict(e, call=0) if e["station"] == station else e for e in commands]
                self.assertFalse(self.split(hold, absent))

    def test_first_different_data_after_one_arm_ends(self):
        first = traced_turn(1, request=5)
        moved = traced_turn(2, rung=5, epoch=1)
        self.assertTrue(self.split(traced_turn(1), first + moved))
        self.assertFalse(self.split(traced_turn(1), first + traced_turn(2)))
        self.assertFalse(self.split(traced_turn(1), traced_turn(1) + moved))
        self.assertFalse(self.split(traced_turn(1) + traced_turn(2), first))


class LostCommand(unittest.TestCase):
    def check(self, bursts):
        from check_call_pair import check_requests
        events = []
        for i, (descriptor, read, decoded, target) in enumerate(bursts, 1):
            closed, ack = traced_turn(i)[2:4]
            closed.update(rung=descriptor, read_rung=read, decoded=decoded, failed=1-decoded)
            events.append(closed)
            if target is not None:
                ack.update(ack_rung=str(target))
                events.append(ack)
        check_requests(events, dict(initial_rung=7, policy="ofdm_rate_commands"), "test")

    def test_latest_settlement_can_be_below_the_highest(self):
        # The descriptor confirms the drop. A failed fallback at 7 proves nothing.
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            self.check([(7, 7, 1, 5), (5, 5, 1, 0), ("", 7, 0, 6)])

    def test_proven_read_after_a_drop_retires_old_settlement(self):
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            self.check([(7, 7, 1, 5), ("", 5, 1, 7)])
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            self.check([(5, 5, 1, 6), ("", 4, 1, 6)])
        self.check([(7, 7, 1, 5), ("", 5, 1, 0), ("", 4, 0, 5)])

    def test_a_drop_cannot_become_a_climb_after_new_proof(self):
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            self.check([(7, 7, 1, 6), ("", 5, 1, 6)])

    def test_changed_proof_retires_a_climb_even_if_the_rung_returns(self):
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            self.check([(5, 5, 1, 6), ("", 4, 1, None), ("", 5, 1, 6)])

    def test_repeat_needs_the_previous_ack_in_this_call(self):
        self.check([(5, 5, 1, 6), (5, 5, 1, 6), ("", 5, 0, 6)])
        self.check([(5, 5, 1, 6), ("", 5, 0, 6), ("", 5, 1, 6)])
        for previous in (0, 4):
            with self.subTest(previous=previous), self.assertRaisesRegex(
                    ValueError, "climb after lost descriptor"):
                self.check([(5, 5, 1, 6), ("", 5, 0, previous), ("", 5, 0, 6)])

    def test_request_range_applies_even_to_drops_and_unit_climbs(self):
        for target in (3, 14):
            with self.subTest(target=target), self.assertRaisesRegex(ValueError, "invalid OFDM"):
                self.check([(13, 13, 1, target)])

    def test_repeat_does_not_cross_calls(self):
        from check_call_pair import check_requests
        first = traced_turn(1, request=5)[2:4]
        second = traced_turn(2, request=5)[2:4]
        second[0].update(rung="", epoch="", call=2)
        second[1].update(call=2)
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            check_requests(first + second, dict(initial_rung=4, policy="ofdm_rate_commands"), "test")


class CommandEvidence(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.a, self.b, self.out = [Path(temp.name) / k for k in ("hold", "commands", "out")]
        for root in (self.a, self.b):
            fixture(root, candidate=True)
            for seed in range(1001, 1009):
                transmitted(root, [traced_turn(i) for i in range(1, 4)], seed)
        plan, = read(self.b / "summary.csv")
        write(self.b / "summary.csv", [dict(plan, arm="commands", policy="ofdm_rate_commands")])

    def commands(self, middle, final):
        transmitted(self.b, [traced_turn(1, request=5), middle, final])

    def reject(self, reason):
        for live in (False, True):
            with self.subTest(live=live), TemporaryDirectory() as tmp:
                out = Path(tmp) / "out"
                with self.assertRaisesRegex(ValueError, reason):
                    report(self.a, self.b, out, live, live)
                self.assertFalse(out.exists())

    def test_first_climb_cannot_hide_a_later_skip(self):
        self.commands(traced_turn(2, rung=5, request=7, epoch=1),
                      traced_turn(3, rung=7, epoch=2))
        self.reject("unsupported climb")
        self.commands(traced_turn(2, rung=5, request=6, epoch=1),
                      traced_turn(3, rung=6, epoch=2))
        report(self.a, self.b, self.out, True, True)
        rows = read(self.out / "decisions.csv")
        self.assertEqual({r["turn"] for r in rows}, {"1", "2"})

    def test_a_lost_ack_still_reports_the_request(self):
        self.commands(traced_turn(2, rung=5, request=7, epoch=1, missed=True),
                      traced_turn(3, rung=5, epoch=1))
        self.reject("unsupported climb")

    def test_an_earlier_valid_seed_cannot_hide_a_later_skip(self):
        self.commands(traced_turn(2, rung=5, epoch=1), traced_turn(3, rung=5, epoch=1))
        transmitted(self.b, [traced_turn(1, request=5),
                             traced_turn(2, rung=5, request=7, epoch=1),
                             traced_turn(3, rung=7, epoch=2)], seed=1008)
        self.reject("0-1008.csv B burst 2 unsupported climb")

    def test_request_needs_its_own_receiver_evidence(self):
        for field, value in (("read_rung", 4), ("decoded", 0)):
            middle = traced_turn(2, rung=5, request=6, epoch=1)
            middle[2][field] = value
            if field == "decoded":
                middle[2]["failed"] = 1
            self.commands(middle, traced_turn(3, rung=6, epoch=2))
            with self.subTest(field=field):
                self.reject("unsupported climb")

    def test_later_ack_must_follow_the_matching_settlement(self):
        for field, value in (("sample", 2200), ("call", 8), ("station", "A")):
            middle = traced_turn(2, rung=5, request=6, epoch=1)
            middle[3][field] = value
            self.commands(middle, traced_turn(3, rung=6, epoch=2))
            with self.subTest(field=field):
                self.reject("unmatched receiver command")

    def test_lost_descriptor_never_authorizes_a_fresh_climb(self):
        # The DATA proves the move to 5, but cannot earn a new climb.
        middle = traced_turn(2, rung=5, request=6, epoch=1, missed=True)
        middle[2].update(rung="", epoch="", read_rung=5)
        self.commands(middle, traced_turn(3, rung=5, epoch=1))
        self.reject("climb after lost descriptor")
        # A drop remains legal.
        middle[3]["ack_rung"] = 4
        self.commands(middle, traced_turn(3, rung=5, epoch=1))
        report(self.a, self.b, self.out, True, True)

    def test_first_descriptor_lost_starts_from_agreed_rung(self):
        first = traced_turn(1, request=5, missed=True)
        first[2].update(rung="", epoch="", read_rung=4)
        transmitted(self.b, [first, traced_turn(2, request=5),
                             traced_turn(3, rung=5, epoch=1)])
        self.reject("climb after lost descriptor")

    def test_consecutive_losses_use_latest_settlement_in_this_call(self):
        from check_call_pair import check_requests
        plan = dict(initial_rung="4", policy="ofdm_rate_commands")
        events = []
        for burst, rung, request in ((1, "4", "5"), (2, "5", "0"),
                                     (3, "", "0"), (4, "", "5")):
            closed, ack = traced_turn(burst)[2:4]
            closed.update(turn="", rung=rung, read_rung=rung or "7", decoded=int(bool(rung)))
            ack.update(turn="", ack_rung=request)
            events.extend((closed, ack))
        check_requests(events, plan, "local")
        ack["ack_rung"] = "6"
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            check_requests(events, plan, "local")
        closed["call"] = ack["call"] = 2
        ack["ack_rung"] = "5"
        with self.assertRaisesRegex(ValueError, "climb after lost descriptor"):
            check_requests(events, plan, "local")

    def test_descriptor_retires_a_command_even_without_an_ack(self):
        first = traced_turn(1, request=5, missed=True)
        silent = traced_turn(2, missed=True)
        silent[2].update(decoded=0, failed=1)
        del silent[3]  # B sent no ACK at all.
        repeat = traced_turn(3, request=5)
        repeat[2].update(rung="", epoch="")
        final = traced_turn(4, rung=5, epoch=1)
        for decoded in (True, False):
            if not decoded:
                silent[2].update(rung="", epoch="")
            hold = [traced_turn(1, missed=True), silent, traced_turn(3), traced_turn(4)]
            transmitted(self.a, hold)
            transmitted(self.b, [first, silent, repeat, final])
            if decoded:
                self.reject("climb after lost descriptor")
            else:
                report(self.a, self.b, self.out, True, True)

    def test_previous_ack_repeated_on_loss_can_reach_the_air(self):
        first = traced_turn(1, request=5, missed=True)
        repeat = traced_turn(2, request=5)
        repeat[2].update(rung="", epoch="")
        transmitted(self.b, [first, repeat, traced_turn(3, rung=5, epoch=1)])
        report(self.a, self.b, self.out, True, True)

    def test_repeating_a_missed_climb_requires_fresh_success(self):
        first = traced_turn(1, request=5, missed=True)
        middle = traced_turn(2, request=5)
        final = traced_turn(3, rung=5, epoch=1)
        middle[2].update(decoded=0, failed=1)
        transmitted(self.b, [first, middle, final])
        self.reject("unsupported climb")
        middle[2].update(decoded=1, failed=0)
        transmitted(self.b, [first, middle, final])
        report(self.a, self.b, self.out, True, True)

    def test_hold_and_multi_rung_drop_without_success_are_legal(self):
        for root in (self.a, self.b):
            plan, = read(root / "summary.csv")
            write(root / "summary.csv", [dict(plan, initial_rung=7)])
            for seed in range(1001, 1009):
                transmitted(root, [traced_turn(i, rung=7) for i in range(1, 4)], seed)
        hold = traced_turn(1, rung=7)
        drop = traced_turn(2, rung=7, request=4)
        for turn in (hold, drop):
            turn[2].update(decoded=0, failed=1)
        # The hold arm must retry the same header before the policies split.
        retry = traced_turn(2, rung=7)
        retry[2].update(decoded=0, failed=1)
        transmitted(self.a, [hold, retry, traced_turn(3, rung=7)])
        transmitted(self.b, [hold, drop, traced_turn(3, epoch=1)])
        report(self.a, self.b, self.out, True, True)


if __name__ == "__main__":
    unittest.main()
