"""Paired sweep deadlines on the 48 kHz air clock. Only synthetic rows."""

from pathlib import Path
import sys
import unittest

if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))

from paired_calls import call_values  # noqa: E402


def score(limit, seconds, ppm=0, delivered=True):
    summary = dict(timeout_samples=limit, clock_ppm=str(ppm), arm="hold",
                   policy="no_receiver_commands", initial_rung="4", file_bytes="16")
    # The sweep writes 17 significant digits. A fixed start can omit the pick and transfer.
    row = dict(seed="1", arm="hold", policy=summary["policy"], elapsed_s=format(seconds, ".17g"),
               connect_s="0.1" if delivered else "", delivered_bytes="16" if delivered else "0",
               sent_rungs="4=1" if delivered else "")
    return call_values(row, summary)


class PairedDeadlines(unittest.TestCase):
    def test_exact_deadline_and_one_sample_late(self):
        # Multiplication by 48000 rounds this exact air edge up.
        for delivered in (True, False):
            with self.subTest(delivered=delivered):
                self.assertEqual(score("48003", 48003 / 48000, delivered=delivered),
                                 (48003 / 48000, 16 if delivered else 0))
                with self.assertRaisesRegex(ValueError, "deadline"):
                    score("48003", 48004 / 48000, delivered=delivered)

    def test_fractional_air_edge_from_a_fast_card(self):
        # At +50 ppm a card's sample 20001 falls at air sample 20000.
        rate = 48000 * (1 + 50e-6)
        self.assertEqual(score("20000", 20001 / rate, ppm=100)[1], 16)
        # At air sample 19999 the card is just under sample 20000.
        with self.assertRaisesRegex(ValueError, "deadline"):
            score("19999", 20000 / rate, ppm=100)

    def test_invalid_sample_limits(self):
        for limit in ("", "0", "-1", "+48000", "048000", "48000.0", "48_000", "４８０００",
                      str(1 << 63), "9" * 20):
            with self.subTest(limit=limit), self.assertRaisesRegex(ValueError, "timeout_samples"):
                score(limit, 1.0)


if __name__ == "__main__":
    unittest.main()
