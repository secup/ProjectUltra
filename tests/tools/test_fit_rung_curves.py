"""The fit finds a known curve and stops, with a reason, on members that hold none."""

import csv
import math
import pathlib
import sys
import tempfile
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parents[2] / "tools"))
import fit_rung_curves as fit  # noqa: E402


def members(fifty_db, ten_db):
    """At each reading the exact shares of a curve, as weights."""
    points = []
    for step in range(-20, 21):
        x = fifty_db + 0.1 * step
        p = 1.0 / (1.0 + math.exp(-fit.LN9 * (x - fifty_db) / (ten_db - fifty_db)))
        points += [(x, True, p), (x, False, 1.0 - p)]
    return points


class Fit(unittest.TestCase):
    def test_a_known_curve(self):
        fifty, ten = fit.logistic(members(2.7, 3.3))
        self.assertAlmostEqual(fifty, 2.7, places=6)
        self.assertAlmostEqual(ten, 3.3, places=6)

    def refuses(self, reason, call, *args):
        with self.assertRaisesRegex(SystemExit, reason):
            call(*args)

    def test_members_without_a_curve(self):
        self.refuses("did not", fit.logistic, [(1.0, True, 1.0), (2.0, True, 1.0)])
        self.refuses("overlap", fit.logistic, [(1.0, False, 1.0), (2.0, True, 1.0)])
        self.refuses("overlap", fit.logistic, [(1.0, False, 1.0), (1.0, True, 1.0)])
        self.refuses("rise", fit.logistic,
                     [(x, not decoded, w) for x, decoded, w in members(2.7, 3.3)])
        self.refuses("without a member", fit.member_curve, {"good": {}})
        self.refuses("two levels", fit.steady_curve, {0: [(1.0, True), (1.1, False)] * 20})

    def write(self, run, seed, **changed):
        """A run of one call at each rung and channel, a member decoded in each."""
        for rung in fit.RUNGS:
            for channel in ("awgn", *fit.FADING):
                out = run / f"{rung}-{channel}"
                out.mkdir(parents=True)
                summary = {**dict.fromkeys(fit.SETTINGS, "1"), "arm": "hold", "channel": channel,
                           "initial_rung": rung, "snr_db": "5", "seeds": "1", "audit_calls": "1",
                           "audit_invalid": "0", **changed}
                reading = {"cell": 0, "seed": seed, "rung": rung, "last": 0, "alone": 1,
                           f"x_db_r{rung}": "2.5"}
                for name, row in (("summary", summary), ("readings", reading),
                                  ("calls", {"cell": 0, "seed": seed, "snr_db": "5"})):
                    with open(out / f"{name}.csv", "w", newline="") as file:
                        rows = csv.DictWriter(file, row)
                        rows.writeheader()
                        rows.writerow(row)
        return run

    def test_only_finished_runs_of_one_setting_are_pooled(self):
        with tempfile.TemporaryDirectory() as scratch:
            root = pathlib.Path(scratch)
            first = self.write(root / "a", 1)
            pooled = fit.readings([first, self.write(root / "b", 2)])
            self.assertEqual(pooled[4]["awgn"], {5.0: [(2.5, True)] * 2})
            self.refuses("twice", fit.readings, [first, first])
            self.refuses("other settings", fit.readings,
                         [first, self.write(root / "c", 3, geometry="narrow")])
            self.refuses("clean air audit", fit.readings,
                         [self.write(root / "d", 4, audit_invalid="1")])
            self.refuses("clean air audit", fit.readings,
                         [self.write(root / "e", 5, audit_calls="0")])
            self.refuses("not calls held", fit.readings,
                         [self.write(root / "f", 6, arm="adapt")])
            self.refuses("its summary's", fit.readings, [self.write(root / "g", 7, snr_db="6")])
            (first / "4-awgn" / "summary.csv").unlink()
            self.refuses("No such file", fit.readings, [first])


if __name__ == "__main__":
    unittest.main()
