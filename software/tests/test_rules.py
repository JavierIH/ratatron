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
    def test_every_rule_brings_the_real_curves_closer(self):
        rules.build()
        files = sorted(glob.glob(os.path.join(paths.SOFTWARE, "calib_data", "2026-*_run.csv")))
        races = {os.path.basename(f): c for f, c in ((f, rules.convert(f)) for f in files) if c}
        self.assertGreaterEqual(len(races), 57)
        off = {}
        for name, *how in rules.SWITCHES:
            curves = [c for c in rules.replay(races, *how) if rules.usable(c)]
            self.assertGreater(len(curves), 200)
            off[name] = rules.rms([rules.left_off(c) for c in curves])
        recorded = rules.rms([c.after for c in curves])
        self.assertGreater(recorded, 11.0)
        self.assertLess(off["every rule"], 6.0)         # mm rms off the line after a curve
        for name in ("FRONT_CURVE 0", "CARRY 0", "STEER_DRIFT 0"):
            self.assertGreater(off[name], off["every rule"] + 1.0, name)
        self.assertGreater(off["none"], 11.0)


if __name__ == "__main__":
    unittest.main()
