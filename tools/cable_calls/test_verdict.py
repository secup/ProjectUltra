"""What cable_calls takes for a fault, and what not, on lines as cable_station tells them."""

import unittest

import verdict
from verdict import Sent

LINE = "received N0AAA 1.bin 00ff"
SENDER = ["item 0 queued ", "notice calling N0BBB", "call calling", "keyed", "released",
          "item 0 sending ", "notice connected to N0BBB", "notice disconnected from N0BBB",
          "item 0 delivered ", "call idle"]
RECEIVER = ["notice connected to N0AAA", "call connected", LINE, "keyed", "released",
            "notice disconnected from N0AAA", "call idle"]


def without(lines, *left_out):
    return [line for line in lines if line not in left_out]


class Faults(unittest.TestCase):
    def faults(self, sender, receiver, stopped=""):
        return verdict.faults_of(Sent(LINE, sender, receiver, stopped))

    def test_a_whole_call_has_none(self):
        self.assertEqual(self.faults(SENDER, RECEIVER), [])

    def test_an_acknowledged_item_that_never_came(self):
        self.assertIn("the sender was told it arrived, and it did not",
                      self.faults(SENDER, without(RECEIVER, LINE)))

    def test_an_item_never_acknowledged(self):
        self.assertEqual(len(self.faults(without(SENDER, "item 0 delivered "), RECEIVER)), 1)

    def test_an_item_that_came_twice(self):
        self.assertEqual(self.faults(SENDER, [*RECEIVER, LINE]),
                         ["the item arrived more than once"])

    def test_one_wrong_byte(self):
        changed = [line.replace("00ff", "00fe") for line in RECEIVER]
        self.assertIn("content arrived that was not sent so", self.faults(SENDER, changed))

    def test_no_end_and_two(self):
        end = "notice disconnected from N0AAA"
        self.assertEqual(self.faults(SENDER, without(RECEIVER, end)),
                         ["the receiver told 0 ends of the call"])
        self.assertEqual(self.faults(SENDER, [*RECEIVER, end]),
                         ["the receiver told 2 ends of the call"])

    def test_a_warning_and_a_crash_message(self):
        self.assertEqual(self.faults([*SENDER, "underruns 1"], [*RECEIVER, "terminating"]),
                         ["the sender told: underruns 1", "the receiver told: terminating"])

    def test_a_station_stopped_half_way(self):
        lost = "connection lost"
        sender = ["notice calling N0BBB", f"item 0 failed {lost}",
                  "notice disconnected from N0BBB"]
        self.assertEqual(self.faults(sender, ["call connected"], "receiver"), [])
        self.assertEqual(len(self.faults(sender, RECEIVER)), 2)
        # The receipt may be what was lost, but never the end the station still there must tell.
        self.assertEqual(self.faults(sender[:2], RECEIVER, "receiver"),
                         ["the sender told 0 ends of the call"])


class Memory(unittest.TestCase):
    def test_a_process_counts_once_it_used_both_bands_and_in_wideband(self):
        memory = verdict.Memory()
        memory.used.add("wide")
        memory.read("wide", 0.0, 60e6)
        memory.used.add("narrow")
        memory.read("narrow", 1.0, 90e6)
        self.assertEqual(memory.readings, [])
        memory.read("wide", 2.0, 80e6)
        self.assertEqual(memory.readings, [(2.0, 80e6)])


class Growth(unittest.TestCase):
    def test_too_few_readings_say_nothing(self):
        self.assertIsNone(verdict.growth_of([(float(k), 1e8) for k in range(7)]))

    def test_a_leak_shows_through_the_noise(self):
        growth = verdict.growth_of([(120.0 * k, 1e8 + 1e6 * k + 2e5 * (-1) ** k)
                                   for k in range(30)])
        self.assertAlmostEqual(growth.per_hour / 30e6, 1.0, delta=0.02)
        self.assertTrue(growth.too_much())

    def test_noise_alone_is_no_leak(self):
        growth = verdict.growth_of([(120.0 * k, 1e8 + 5e6 * (k * 7 % 5)) for k in range(30)])
        self.assertFalse(growth.too_much())


if __name__ == "__main__":
    unittest.main()
