"""Vector-field path following and course hold, producing a bank-angle command.

Outer loop of the guidance stack. The autopilot underneath (ArduPlane here) only has to track
the bank angle and hold airspeed and altitude.

    path manager  ->  vector field (course command)  ->  course hold (bank command)  ->  autopilot

Vector fields: Nelson, Barber, McLain and Beard, "Vector field path following for miniature air
vehicles", IEEE Transactions on Robotics 23(3), 2007; Beard and McLain, Small Unmanned Aircraft, ch. 10.
"""
from dataclasses import dataclass

import numpy as np

from .paths import Arc, Line, wrap_pi

G = 9.81


@dataclass
class Gains:
    chi_inf: float = np.radians(60)   # rad, approach angle far from a line
    k_path: float = 0.015             # 1/m
    k_orbit: float = 2.5
    k_course: float = 1.6             # rad bank per rad course error
    max_bank: float = np.radians(40)  # rad

    @classmethod
    def from_config(cls, g):
        return cls(chi_inf=np.radians(g['chi_inf']), k_path=g['k_path'], k_orbit=g['k_orbit'],
                   k_course=g['k_course'], max_bank=np.radians(g['max_bank']))


def line_course(seg: Line, p, chi, gains: Gains):
    """Commanded course toward and along a straight line."""
    e = seg.cross_track(p)
    chi_q = seg.chi + 2 * np.pi * np.round((chi - seg.chi) / (2 * np.pi))   # unwrap next to current course
    return chi_q - gains.chi_inf * (2 / np.pi) * np.arctan(gains.k_path * e)


def orbit_course(seg: Arc, p, chi, gains: Gains):
    """Commanded course for converging onto and circling the arc's circle."""
    d = np.asarray(p, float) - seg.center
    dist = float(np.hypot(d[0], d[1]))
    phi = float(np.arctan2(d[1], d[0]))
    phi += 2 * np.pi * np.round((chi - phi) / (2 * np.pi))
    return phi + seg.lam * (np.pi / 2 + np.arctan(gains.k_orbit * (dist - seg.r) / seg.r))


class Follower:
    """Walks the segment list and turns position and ground velocity into a bank command."""

    def __init__(self, segs, gains: Gains, loop=True):
        self.segs, self.gains, self.loop = segs, gains, loop
        self.i = 0
        self.laps = 0
        self.done = False

    @property
    def seg(self):
        return self.segs[self.i]

    def _advance(self, p):
        # A segment can be passed in one step only at very low rates; loop to be safe.
        for _ in range(len(self.segs)):
            if not self.seg.finished(p):
                return
            self.i += 1
            if self.i == len(self.segs):
                self.laps += 1
                if not self.loop:
                    self.i -= 1
                    self.done = True
                    return
                self.i = 0

    def update(self, p, v):
        """p: position (N, E) in m. v: ground velocity (N, E) in m/s.
        Returns dict with bank command (rad) and the intermediate signals for logging."""
        p = np.asarray(p, float)
        self._advance(p)
        vg = float(np.hypot(v[0], v[1]))
        chi = float(np.arctan2(v[1], v[0]))
        seg, g = self.seg, self.gains
        if isinstance(seg, Line):
            chi_c = line_course(seg, p, chi, g)
            ff = 0.0
        else:
            chi_c = orbit_course(seg, p, chi, g)
            ff = seg.lam * np.arctan(vg ** 2 / (G * seg.r))     # bank to hold the circle at this groundspeed
        err = float(wrap_pi(chi_c - chi))
        bank = float(np.clip(ff + g.k_course * err, -g.max_bank, g.max_bank))
        return {'bank_cmd': bank, 'chi': chi, 'chi_cmd': float(wrap_pi(chi_c)), 'chi_err': err,
                'bank_ff': float(ff), 'xtrack': seg.cross_track(p), 'seg': self.i, 'lap': self.laps,
                'vg': vg}
