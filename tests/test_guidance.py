import unittest

import numpy as np
import yaml

from guidance.follower import Follower, Gains, line_course
from guidance.kinematic import simulate
from guidance.paths import Arc, Line, distance_to_path, fillet_path, turn_radius

CFG = yaml.safe_load(open('config/sitl_plane.yaml'))
R = turn_radius(CFG)
WPS = CFG['mission']['waypoints']


class Paths(unittest.TestCase):
    def test_fillet_is_continuous_and_tangent(self):
        segs = fillet_path(WPS, R)
        self.assertEqual(len(segs), 2 * len(WPS))
        for a, b in zip(segs, segs[1:] + segs[:1]):
            self.assertLess(np.linalg.norm(a.end - b.start), 1e-6)
        for s in segs:
            if isinstance(s, Arc):
                self.assertAlmostEqual(np.linalg.norm(s.start - s.center), R, places=6)
                self.assertAlmostEqual(np.linalg.norm(s.end - s.center), R, places=6)

    def test_right_turn_has_positive_direction(self):
        segs = fillet_path([[0, 0], [1000, 0], [1000, 1000], [0, 1000]], 100)   # N, E, S, W: clockwise
        arcs = [s for s in segs if isinstance(s, Arc)]
        self.assertTrue(all(a.lam == 1 for a in arcs))
        self.assertTrue(all(abs(a.sweep - np.pi / 2) < 1e-9 for a in arcs))

    def test_short_leg_rejected(self):
        with self.assertRaises(ValueError):
            fillet_path([[0, 0], [100, 0], [100, 100]], 200, closed=False)

    def test_cross_track_sign(self):
        line = Line([0, 0], [100, 0])                 # flying north
        self.assertGreater(line.cross_track([50, 10]), 0)   # east of it is to the right
        self.assertLess(line_course(line, [50, 10], 0.0, Gains()), 0)   # so turn left


class Following(unittest.TestCase):
    def run_case(self, wind):
        segs = fillet_path(WPS, R)
        f = Follower(segs, Gains.from_config(CFG['guidance']), loop=True)
        log = simulate(f, p0=[0, -200], psi0=0.0, wind=wind, t_end=900)
        settled = log[log[:, 7] >= 1]                  # second lap onward
        d = np.array([distance_to_path(r[1:3], segs) for r in settled])
        return log, d

    def test_calm_tracking(self):
        log, d = self.run_case((0, 0))
        self.assertGreaterEqual(log[-1, 7], 1)
        self.assertLess(np.sqrt(np.mean(d ** 2)), 3.0)
        self.assertLess(d.max(), 15.0)

    def test_wind_tracking(self):
        log, d = self.run_case((0, 8))                 # 8 m/s wind blowing toward the east
        self.assertLess(np.sqrt(np.mean(d ** 2)), 6.0)
        self.assertLess(np.abs(log[:, 4]).max(), np.radians(40) + 1e-9)


if __name__ == '__main__':
    unittest.main()
