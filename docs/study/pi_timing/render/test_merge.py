"""merge.py gives a verdict only on complete outputs (Codex on #351)."""

import contextlib
import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import merge  # noqa: E402

HEAD = "| geometry | rung | members | keying | order | cache | mean ms | p99 ns | max ns | R | fits |"
RULE = "| --- | ---: | ---: | --- | --- | --- | ---: | ---: | ---: | ---: | --- |"
CASES = (("robust", "2", "3", "PTT", "up-down", "direct"), ("wide", "4", "13", "PTT", "up-down", "cold"))
REGISTERED = [(75601, 75650), (75651, 75700), (75701, 75750), (75751, 75800)]


def output(first, last, times, footer=merge.FOOTER, extra_rows=()):
    rows = [f"| {' | '.join(c)} | 1.00 | {t} | {t} | 0 | no |" for c, t in zip(CASES, times)]
    rows += list(extra_rows)
    lines = [f"seeds {first}-{last}, first prefix = the whole job (S4a)", "", HEAD, RULE, *rows, ""]
    lines += ["hot (rendered ahead): T = 1 ns", "cold (a rung move): T = 1 ns"]
    if footer is not None:
        lines.append(footer)
    return "\n".join(lines) + "\n"


class MergeTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()

    def tearDown(self):
        self.dir.cleanup()

    def write(self, name, text):
        path = os.path.join(self.dir.name, name)
        with open(path, "w", encoding="utf-8") as f:
            f.write(text)
        return path

    def four(self, slow=300_000_000):
        return [self.write(f"out_{a}.md", output(a, b, (slow if a == 75701 else 1000, 2000)))
                for a, b in REGISTERED]

    def test_the_slowest_worker_wins_in_any_order(self):
        paths = self.four(slow=400_000_000)
        for order in (paths, list(reversed(paths))):
            runs = merge.gather(REGISTERED, order)
            self.assertEqual(max(r[CASES[0]][1] for r in runs), 400_000_000)
        with contextlib.redirect_stdout(io.StringIO()) as out:
            merge.report(merge.gather(REGISTERED, paths))
        self.assertIn(f"| {merge.allowance(400_000_000)} |", out.getvalue())
        self.assertEqual(merge.allowance(400_000_000), 31479)

    def test_a_duplicated_block_is_refused(self):
        paths = self.four()
        paths[3] = paths[0]
        with self.assertRaises(merge.Refused):
            merge.gather(REGISTERED, paths)

    def test_a_dropped_file_is_refused(self):
        with self.assertRaises(merge.Refused):
            merge.gather(REGISTERED, self.four()[:3])

    def test_a_truncated_footer_is_refused(self):
        paths = self.four()
        paths[1] = self.write("cut.md", output(75651, 75700, (1, 2), footer=None))
        with self.assertRaises(merge.Refused):
            merge.gather(REGISTERED, paths)

    def test_a_mismatch_is_refused(self):
        paths = self.four()
        paths[2] = self.write(
            "pair.md", output(75701, 75750, (1, 2), footer="cold/hot pairs that played differently: 1"))
        with self.assertRaises(merge.Refused):
            merge.gather(REGISTERED, paths)

    def test_a_duplicated_row_is_refused(self):
        paths = self.four()
        twice = f"| {' | '.join(CASES[0])} | 1.00 | 5 | 5 | 0 | no |"
        paths[0] = self.write("twice.md", output(75601, 75650, (1, 2), extra_rows=(twice,)))
        with self.assertRaises(merge.Refused):
            merge.gather(REGISTERED, paths)

    def test_one_registered_interval_reads_one_file(self):
        path = self.write("one.md", output(75601, 75800, (7, 8)))
        runs = merge.gather([(75601, 75800)], [path])
        self.assertEqual(runs[0][CASES[1]], (1.0, 8))


if __name__ == "__main__":
    unittest.main()
