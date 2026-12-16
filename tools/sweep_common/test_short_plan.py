#!/usr/bin/env python3
"""Short-call planning against constructed outcomes, independent of the simulation."""
import io
import os
import sys
import unittest
from collections import Counter, defaultdict
from pathlib import Path

sys.dont_write_bytecode = True
HERE = Path(__file__).resolve().parent
sys.path.insert(0, os.fspath(HERE))
import short_plan as plan  # noqa: E402
import short_call as study  # noqa: E402
import short_manifest as manifest  # noqa: E402


def results(blocks, base, change):
    for size, cell, start, count in blocks:
        key = cell.removeprefix("topup_")
        channel, snr, dial, ppm, mode, scene, _ = manifest.GRID[key]
        arms, calls = manifest.layout(size, cell)
        for seed in range(start, start + count):
            for a, b in arms:
                for call in range(calls):
                    row = base._replace(file_bytes=size, cell=cell, seed=seed, call=call,
                                        channel=channel, snr_db=snr, dial_hz=dial, clock_ppm=ppm,
                                        keying=mode, contention=scene, caller_short=a,
                                        callee_short=b)
                    yield change(row)


def walk(generator, base, change):
    all_blocks, rows = [], []
    blocks = next(generator)
    while True:
        all_blocks.extend(blocks)
        batch = list(results(blocks, base, change))
        rows.extend(batch)
        try:
            blocks = generator.send(batch)
        except StopIteration:
            break
    manifest.check(io.StringIO(plan.roster(all_blocks)), rows)
    return all_blocks, rows


class PlanTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.base = study.read([HERE / "short_call_cases.csv"])[0]

    def test_grid_and_arms(self):
        first = next(plan.messages("messages"))
        self.assertEqual(len(first), 24)
        self.assertEqual(first[0], (256, "awgn_m12", 1080000, 20))
        self.assertEqual(first[-1], (256, "sharedhash_good_0", 1080460, 20))
        lines = plan.roster(first).splitlines()
        self.assertEqual(lines[15], "256,mixed10_awgn_0,1080280,20,00+10,1")
        self.assertEqual(lines[-1], "256,sharedhash_good_0,1080460,20,00+11,2")
        args = plan.command(first[12], (1, 1), 3, "out.csv")
        options = dict(zip(args[::2], args[1::2]))
        self.assertEqual(options["--timeout-s"], "300")
        self.assertEqual(options["--dial-hz"], "7.3")
        self.assertEqual(options["--clock-ppm"], "100")
        self.assertEqual(options["--short-attempts"], "1,1")
        with self.assertRaises(ValueError):
            plan.command(first[14], (1, 1), 3, "out.csv")

    def test_batch_is_complete_before_adaptation(self):
        batches = plan.messages("messages")
        first = next(batches)
        rows = list(results(first, self.base, lambda r: r))
        self.assertEqual(len(rows), 1280)
        with self.assertRaisesRegex(ValueError, "missing"):
            batches.send(rows[2:])

    def test_topup_matches_one_seed_at_a_time(self):
        def change(r):
            a = r.seed % 3 == 0 or r.cell == "awgn_m6"
            b = r.seed % 7 == 0 or r.cell == "awgn_m12"
            return r._replace(f3_named=224 if a else 336, f4_named=224 if b else 336)

        blocks, rows = walk(plan.messages("after_gap"), self.base, change)
        counts, named = defaultdict(list), Counter()
        seen = 0
        for row in rows:
            if study.arm(row) != (1, 1) or row.contention != "none":
                continue
            if study.top_up(row):
                self.assertEqual(row.seed, 1_084_480 + seen)
                self.assertEqual(row.cell, study.next_topup(counts, named))
                seen += 1
            for frame, code in ((3, row.f3_named), (4, row.f4_named)):
                if code == 224:
                    counts[row.channel, frame].append(1)
                    if not study.top_up(row):
                        named[row.cell, frame] += 1
        self.assertGreater(seen, 0)
        self.assertLess(len(blocks) - 24, seen)
        self.assertTrue(seen == 1000 or study.next_topup(counts, named) is None)

    def test_topup_cap(self):
        blocks, _ = walk(plan.messages("messages"), self.base,
                         lambda r: r._replace(f3_named=336, f4_named=336))
        self.assertEqual(sum(b.count for b in blocks[24:]), 1000)
        self.assertTrue(all(b.cell == "topup_awgn_m12" for b in blocks[24:]))

    def test_shared_range_needs_first_message_score(self):
        blocks, rows = walk(plan.transfers("after_margin"), self.base,
                            lambda r: r._replace(short_done=1, fallback=0, burst1_named=1))
        self.assertEqual(len(blocks), 400)
        self.assertEqual(len(rows), 800)
        self.assertEqual(set(r.cell for r in rows), set(manifest.CODE_CELLS))
        self.assertFalse(any(r.file_bytes == manifest.MESSAGE for r in rows))
        self.assertEqual(set(r.channel for r in rows), set(manifest.CHANNELS))

    def test_transfer_schedule(self):
        for phase, first, stop in (("bursts", 1_086_000, 1_088_000),
                                   ("after_margin", 1_089_000, 1_091_000)):
            for never in (True, False):
                def change(r):
                    return r._replace(short_done=int(r.seed % 7 != 0),
                                      fallback=int(r.seed % 5 == 0),
                                      burst1_named=int(not never and r.seed % 3 != 0))

                actual, _ = walk(plan.transfers(phase), self.base, change)
                counts = Counter()
                expected = []
                seed = first
                while seed < stop and any(counts[c] < 100 for c in manifest.CHANNELS):
                    for cell in manifest.CODE_CELLS:
                        ch = manifest.GRID[cell][0]
                        if counts[ch] < 100 and seed < stop:
                            expected.append((4096, cell, seed, 1))
                            if not never and seed % 3 and seed % 5 and seed % 7:
                                counts[ch] += 1
                            seed += 1
                self.assertEqual(actual, expected)
                if never:
                    self.assertEqual(len(actual), 2000)
                else:
                    self.assertEqual(list(counts.values()), [100] * 4)


if __name__ == "__main__":
    unittest.main()
