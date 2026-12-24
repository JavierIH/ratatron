#!/usr/bin/env python3
"""The races' position rules on the robot's own recordings (software/calib_data/, 09-26 to 11-17), no simulator."""
import glob
import os
import sys
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))

from ratatron import paths  # noqa: E402
from ratatron.calib import rules  # noqa: E402


class RealRaces(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rules.build()
        cls.files = sorted(glob.glob(os.path.join(paths.SOFTWARE, "calib_data", "2026-*_run.csv")))

    def left(self, **venue):
        """mm rms off the line after a curve: as recorded and with each set of rules."""
        table = rules.table(self.files, **venue)
        self.assertGreaterEqual(len({c.race for c in table["none"]}), 55)
        self.assertGreater(min(map(len, table.values())), 200)
        return rules.rms([c.after for c in table["none"]]), {n: rules.rms(map(rules.left_off, c)) for n, c in table.items()}

    def test_every_rule_brings_the_real_curves_closer(self):
        recorded, off = self.left()
        self.assertGreater(recorded, 11.0)
        self.assertLess(off["every rule"], 6.0)
        for name in ("FRONT_CURVE 0", "CARRY 0", "STEER_DRIFT 0"):
            self.assertGreater(off[name], off["every rule"] + 1.0, name)
        self.assertGreater(off["none"], 11.0)

    def test_another_venue(self):
        """100 counts more bring every wall nearer, SL + SR 17 mm; walls that reflect 15 % less take them 24 mm away. Learnt
        between two walls and taken off the four sensors, the rules do nearly as much as at home."""
        for venue, gain in (({"light": 100}, 4.0), ({"walls": 0.85}, 6.0), ({"walls": 1.15}, 3.0)):
            _, off = self.left(**venue)
            self.assertLess(off["every rule"], 6.3, venue)
            self.assertGreater(off["LIGHT 0"], off["every rule"] + gain, venue)


if __name__ == "__main__":
    unittest.main()
