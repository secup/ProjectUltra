"""Pinned single-frame and burst accounting, without running the modem."""

import csv
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parent))
import v1_evidence as v1


def frame(**changes):
    return dict(dict(station="A", key_down=0, queued=24000, samples=150000, frame_start=25000,
                     frame_end=175000, completed=1, member=0, members=1, seq=7,
                     waveform="OFDM-CHIRP", modulation="QPSK", rate="R1/2",
                     codewords=8, symbol_samples=1120, coded_bits_per_symbol=118,
                     air_bits=5184, info_bits=2560, capacity_bytes=312,
                     data_samples=51*1120, raw_bps=48000*59/1120,
                     block_bps=48000*2560/(51*1120), session_rate="R3/4",
                     pad=0, compact=1), **changes)


def files(root, keys, frames):
    for name, header, rows in (("levels", v1.LEVELS, keys), ("v1_data", v1.DATA, frames)):
        with (root / (name + ".csv")).open("w", encoding="utf-8", newline="") as out:
            writer = csv.DictWriter(out, fieldnames=header)
            writer.writeheader()
            writer.writerows(rows)


def level(**changes):
    return dict(dict(station="A", queued=24000, samples=150000,
                     raw_peak=0.4, gain=1.25, played=1), **changes)


class RecordedTest(unittest.TestCase):
    def setUp(self):
        tmp = TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)

    def test_lone_and_compact(self):
        files(self.root, [level()], [frame()])
        data = v1.ledger(self.root, 175000, True, "wide")
        self.assertEqual((data.turns, data.members, data.capacity), (1, 1, 312))
        self.assertEqual(data.modes[0][2], "R1/2")
        for edit in (dict(raw_bps=48000*59/1152), dict(symbol_samples=1152),
                     dict(session_rate="R1/4"), dict(codewords=4), dict(seq=65536),
                     dict(info_bits=2592), dict(data_samples=50*1120), dict(raw_bps="nan"),
                     dict(frame_end=174999), dict(capacity_bytes=301), dict(compact=0),
                     dict(key_down=1), dict(station="B"), dict(queued=0)):
            with self.subTest(edit=edit), self.assertRaises(ValueError):
                files(self.root, [level()], [frame(**edit)])
                v1.ledger(self.root, 175000, True, "wide")

    def test_each_band_has_its_own_waveform(self):
        # 8PSK R2/3 on 21 carriers, three of them pilots: 96 symbols of 2240 samples.
        narrow = dict(waveform="OFDM-NARROW", modulation="8PSK", rate="R2/3", session_rate="R2/3",
                      symbol_samples=2240, coded_bits_per_symbol=63, info_bits=3456,
                      capacity_bytes=424, data_samples=96*2240, raw_bps=900,
                      block_bps=48000*3456/(96*2240), samples=250000, frame_end=275000)
        files(self.root, [level(samples=250000)], [frame(**narrow)])
        self.assertEqual(v1.ledger(self.root, 275000, True, "narrow").modes[0][0], "OFDM-NARROW")
        # Only the wide band lowers a lone frame's rate under its session's.
        files(self.root, [level(samples=250000)], [frame(**dict(narrow, session_rate="R3/4"))])
        with self.assertRaisesRegex(ValueError, "unexpected lone code"):
            v1.ledger(self.root, 275000, True, "narrow")
        files(self.root, [level(samples=250000)], [frame(**narrow)])
        with self.assertRaises(ValueError):
            v1.ledger(self.root, 275000, True, "wide")
        files(self.root, [level()], [frame()])
        with self.assertRaises(ValueError):
            v1.ledger(self.root, 175000, True, "narrow")

    def test_a_false_answer_can_open_a_wideband_session_at_500_hz(self):
        files(self.root, [level()], [frame()])
        self.assertEqual(v1.ledger(self.root, 175000, False, "narrow").modes[0][0], "OFDM-CHIRP")
        # A call whose peer received never does, the row still holds the wideband's numbers, and a station
        # keeps to one session.
        with self.assertRaisesRegex(ValueError, "a receipt in another band's mode"):
            v1.ledger(self.root, 175000, True, "narrow")
        files(self.root, [level()], [frame(symbol_samples=2240)])
        with self.assertRaisesRegex(ValueError, "symbol_samples"):
            v1.ledger(self.root, 175000, False, "narrow")
        narrow = dict(waveform="OFDM-NARROW", modulation="8PSK", rate="R2/3", session_rate="R2/3",
                      symbol_samples=2240, coded_bits_per_symbol=63, info_bits=3456,
                      capacity_bytes=424, data_samples=96*2240, raw_bps=900,
                      block_bps=48000*3456/(96*2240), samples=250000, key_down=1, queued=180000,
                      frame_start=181000, frame_end=431000)
        files(self.root, [level(), level(queued=180000, samples=250000)], [frame(), frame(**narrow)])
        with self.assertRaisesRegex(ValueError, "a session in two bands"):
            v1.ledger(self.root, 431000, False, "narrow")

    def test_a_false_answer_can_name_a_rate_outside_the_table(self):
        # 64QAM R1/3, seven codewords: 5 of 21 carriers are pilots, 48 symbols. v1 sizes it as R1/2.
        ofdm = dict(waveform="OFDM-NARROW", modulation="64QAM", codewords=7, symbol_samples=2240,
                    coded_bits_per_symbol=126, air_bits=4536, info_bits=2240, capacity_bytes=272,
                    data_samples=48*2240, raw_bps=1350, block_bps=48000*2240/(48*2240))
        # DBPSK carries the rate itself: 216 or 567 bits of 648.
        mc = {rate: dict(waveform="MC-DPSK", modulation="DBPSK", codewords=1, symbol_samples=1024,
                         coded_bits_per_symbol=8, air_bits=648, info_bits=info, capacity_bytes=info//8 - 4,
                         data_samples=81*1024, raw_bps=48000*8*bits/(1024*648),
                         block_bps=48000*info/(81*1024))
              for rate, bits, info in (("R1/3", 216, 184), ("R7/8", 567, 528))}
        for rate in v1.UNLISTED:
            for band, row in (("narrow", ofdm), ("wide", mc[rate])):
                with self.subTest(rate=rate, waveform=row["waveform"]):
                    files(self.root, [level()], [frame(rate=rate, session_rate=rate, **row)])
                    self.assertEqual(v1.ledger(self.root, 175000, False, band).modes[0][2], rate)
                    with self.assertRaisesRegex(ValueError, "a rate v1 does not use"):
                        v1.ledger(self.root, 175000, True, band)
        files(self.root, [level()], [frame(rate="R2/5", session_rate="R2/5", **ofdm)])
        with self.assertRaisesRegex(ValueError, "unsupported v1 coding"):
            v1.ledger(self.root, 175000, False, "narrow")

    def test_data_cannot_play_before_queueing(self):
        for queued in (25001, 180000):
            with self.subTest(queued=queued), self.assertRaisesRegex(ValueError, "key span"):
                files(self.root, [level(queued=queued)], [frame(queued=queued)])
                v1.ledger(self.root, 175000, True, "wide")
        files(self.root, [level(queued=25000)], [frame(queued=25000)])
        self.assertEqual(v1.ledger(self.root, 175000, True, "wide").turns, 1)

    def test_played_data_keys_are_serial_per_station(self):
        # The next transmission can queue before the first finishes playing.
        for who, start in (("A", 175000), ("B", 25000), ("A", 174999)):
            keys = [level(), level(station=who)]
            b = frame(station=who, key_down=int(who == "A"), frame_start=start,
                      frame_end=start + 150000)
            files(self.root, keys, [frame(), b])
            if who == "A" and start < 175000:
                with self.assertRaisesRegex(ValueError, "overlap"):
                    v1.ledger(self.root, 325000, True, "wide")
            else:
                self.assertEqual(v1.ledger(self.root, 325000, True, "wide").turns, 1 + int(who == "A"))

    def test_pad_and_repeat(self):
        a = frame(members=2, session_rate="R1/2")
        b = dict(a, pad=1, compact=0, capacity_bytes=0, member=1)
        c = frame(key_down=1, queued=180000, frame_start=181000, frame_end=331000)
        keys = [level(), level(queued=180000)]
        files(self.root, keys, [a, b, c])
        good = v1.ledger(self.root, 331000, True, "wide")
        self.assertEqual((good.turns, good.members, good.pads, good.capacity), (2, 3, 1, 624))
        for rows in ([a], [a, b, c, a, b], [a, a], [b, a], [a, dict(b, capacity_bytes=312)]):
            with self.subTest(rows=rows), self.assertRaises(ValueError):
                files(self.root, keys, rows)
                v1.ledger(self.root, 331000, True, "wide")

    def test_unplayed_and_after_cutoff(self):
        for key, row in [(level(), frame(completed=0)),
                         (level(played=0), frame(frame_start=-1, frame_end=-1, completed=0))]:
            files(self.root, [key], [row])
            data = v1.ledger(self.root, 174999, False, "wide")
            self.assertEqual((data.members, data.capacity, data.incomplete), (0, 0, 1))
            with self.assertRaises(ValueError):
                v1.ledger(self.root, 174999, True, "wide")
        files(self.root, [level()], [frame()])
        with self.assertRaises(ValueError):
            v1.ledger(self.root, 174999, True, "wide")

    def test_full_header_and_missing_data(self):
        files(self.root, [level()], [frame(session_rate="R1/2", compact=0, capacity_bytes=301)])
        self.assertEqual(v1.ledger(self.root, 175000, True, "wide").capacity, 301)
        files(self.root, [level()], [])
        with self.assertRaises(ValueError):
            v1.ledger(self.root, 175000, True, "wide")
        self.assertEqual(v1.ledger(self.root, 175000, False, "wide").modes, ())

    def test_fast_preserves_information_with_fewer_symbols(self):
        for mod, bits in [("16FSK", 1944), ("16FSK-F", 976)]:
            samples = bits // 4 * 1024
            r = frame(waveform="MC-DPSK", modulation=mod, rate="R1/4", codewords=3,
                      symbol_samples=1024, coded_bits_per_symbol=4, air_bits=bits,
                      info_bits=448, capacity_bytes=52, data_samples=samples,
                      samples=600000, frame_end=625000, session_rate="R1/4",
                      raw_bps=48000*4*486/(1024*bits), block_bps=48000*448/samples)
            files(self.root, [level(samples=600000)], [r])
            self.assertEqual(v1.ledger(self.root, 625000, True, "wide").capacity, 52)
            files(self.root, [level(samples=600000)], [dict(r, air_bits=972)])
            with self.assertRaises(ValueError):
                v1.ledger(self.root, 625000, True, "wide")


if __name__ == "__main__":
    unittest.main()
