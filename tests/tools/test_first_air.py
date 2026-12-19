"""Synthetic timelines only. The durations here are arbitrary sample counts."""

from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.dont_write_bytecode = True
sys.path.insert(0, str(Path(__file__).resolve().parent))
from first_air import opening  # noqa: E402
from paired_calls import Call  # noqa: E402


HEAD = "A,data_head,DATA,2,turn=1 epoch=0"
MISS = "A,lost,DATA,2,turn=1 epoch=0 slot=0 seq=0 bytes=0..50 accepted=0 callsign=0..18"
HIT = "A,useful,DATA,2,turn=1 epoch=0 slot=1 seq=1 bytes=50..60 accepted=1"
COPY = "A,useful,DATA,2,turn=1 epoch=0 slot=2 seq=0 bytes=0..50 accepted=1 callsign=0..18"


class FirstAirTest(unittest.TestCase):
    def check(self, *slices, rung="2", short="1", starts=None):
        record = dict(first_sent_rung=rung, short_done=short, stream_bytes="60")
        call = Call(0, 1, "", None, record)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "timeline-0-1.csv"
            times = starts if starts is not None else range(len(slices))
            path.write_text("start,end,station,category,kind,rung,detail\n" +
                            "".join(f"{i},{i+1},{s}\n" for i, s in zip(times, slices)),
                            encoding="utf-8")
            return opening(path, call)

    def test_no_completed_data(self):
        self.assertIsNone(self.check("A,open,,,-", rung=""))
        with self.assertRaises(ValueError):
            self.check(HEAD)
        with self.assertRaises(ValueError):
            self.check(MISS, rung="")

    def test_robust_credit_after_radio_splits(self):
        deaf = MISS.replace(",lost,", ",deaf,") + " deaf=AB"
        refused = HIT.replace("useful", "refused").replace("accepted=1", "accepted=0")
        self.assertIs(self.check(HEAD, deaf, MISS, refused, COPY, COPY + " clipped=B", HEAD), True)
        redundant = COPY.replace("useful", "redundant").replace("accepted=1", "accepted=0")
        self.assertIs(self.check(HEAD, MISS, HIT, redundant, HEAD), True)
        self.assertIs(self.check(HEAD, MISS, refused, redundant, HEAD), False)

    def test_first_air_only_even_when_retry_gets_credit(self):
        late = "A,late,DATA,4,turn=1 epoch=0 delay_samples=1"
        lost = "A,lost,DATA,4,turn=1 epoch=0 slot=0 seq=0 bytes=0..60 accepted=0"
        retry = "A,useful,DATA,4,turn=2 epoch=0 slot=0 seq=0 bytes=0..60 accepted=1"
        self.assertIs(self.check(late, lost, ",turnaround,,,-", retry, rung="4", short="0"), False)

    def test_split_member_must_be_contiguous(self):
        for starts in ((0, 1, 1), (0, 1, 3)):
            with self.subTest(starts=starts), self.assertRaises(ValueError):
                self.check(MISS, HIT, HIT + " clipped=A", starts=starts)

    def test_reject_inconsistent_slices_even_after_credit(self):
        for bad in (COPY.replace("turn=1", "turn=2"), COPY.replace("epoch=0", "epoch=1"),
                    COPY.replace("DATA,2", "DATA,3"), COPY.replace("slot=2", "slot=3"),
                    COPY.replace("seq=0", "seq=1"), COPY.replace("0..50", "0..49"),
                    COPY.replace("callsign=0..18", "callsign=0..17"),
                    COPY.replace("accepted=1", "accepted=0"), COPY + " accepted=1",
                    COPY.replace("accepted=1", "accepted=2"), COPY.replace("useful", "duplicate")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                self.check(MISS, HIT, bad)
        with self.assertRaises(ValueError):
            self.check(MISS, HIT, HEAD, COPY)
        with self.assertRaises(ValueError):
            refused = HIT.replace("useful", "refused").replace("accepted=1", "accepted=0")
            self.check(MISS, HIT, refused)

    def test_first_decoded_copy_owns_acceptance(self):
        for first in (MISS.replace("lost", "redundant"),
                      MISS.replace("lost", "useful").replace("accepted=0", "accepted=1")):
            with self.subTest(first=first), self.assertRaises(ValueError):
                self.check(first, HIT, COPY)


if __name__ == "__main__":
    unittest.main()
