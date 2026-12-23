"""The fit finds a known curve and stops, with a reason, on members that hold none."""

import math
import pathlib
import sys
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


if __name__ == "__main__":
    unittest.main()
