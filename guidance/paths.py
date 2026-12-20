"""Flyable paths: straight lines joined by constant-radius arcs (fillets).

Frame: local North-East, metres. Course chi is measured from North, clockwise positive,
so chi = atan2(east, north). Arc direction lam = +1 is a right (clockwise) turn, -1 is left.

Reference: R. W. Beard and T. W. McLain, Small Unmanned Aircraft, Princeton, 2012, ch. 11 (fillet paths).
"""
from dataclasses import dataclass

import numpy as np


def wrap_pi(a):
    """Wrap an angle to [-pi, pi)."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def unit(v):
    n = np.linalg.norm(v)
    if n < 1e-9:
        raise ValueError('zero-length vector')
    return v / n


@dataclass
class Line:
    """Straight segment from start to end. Leaving it is decided by the half-plane through end."""
    start: np.ndarray
    end: np.ndarray

    def __post_init__(self):
        self.start = np.asarray(self.start, float)
        self.end = np.asarray(self.end, float)
        self.q = unit(self.end - self.start)              # unit direction
        self.chi = float(np.arctan2(self.q[1], self.q[0]))
        self.length = float(np.linalg.norm(self.end - self.start))

    def cross_track(self, p):
        """Signed distance from the line, positive to the right of the direction of travel."""
        d = np.asarray(p, float) - self.start
        return float(-self.q[1] * d[0] + self.q[0] * d[1])

    def finished(self, p):
        return float(np.dot(np.asarray(p, float) - self.end, self.q)) >= 0.0

    def sample(self, n=50):
        t = np.linspace(0, 1, n)[:, None]
        return self.start + t * (self.end - self.start)


@dataclass
class Arc:
    """Arc of radius r about center, flown in direction lam, from point start to point end."""
    center: np.ndarray
    r: float
    lam: int
    start: np.ndarray
    end: np.ndarray
    exit_dir: np.ndarray       # unit direction of the next line: the arc is left on crossing its half-plane

    def __post_init__(self):
        self.center = np.asarray(self.center, float)
        self.start = np.asarray(self.start, float)
        self.end = np.asarray(self.end, float)
        self.exit_dir = np.asarray(self.exit_dir, float)
        a0, a1 = self._angle(self.start), self._angle(self.end)
        sweep = (a1 - a0) % (2 * np.pi) if self.lam > 0 else (a0 - a1) % (2 * np.pi)
        self.sweep = float(sweep)
        self.length = float(self.r * sweep)

    def _angle(self, p):
        d = np.asarray(p, float) - self.center
        return float(np.arctan2(d[1], d[0]))

    def cross_track(self, p):
        """Signed distance from the circle, positive to the right of the direction of travel.
        For a right turn the right side is the inside, so outside the circle is negative."""
        d = float(np.linalg.norm(np.asarray(p, float) - self.center))
        return -self.lam * (d - self.r)

    def finished(self, p):
        return float(np.dot(np.asarray(p, float) - self.end, self.exit_dir)) >= 0.0

    def sample(self, n=50):
        a0 = self._angle(self.start)
        a = a0 + self.lam * np.linspace(0, self.sweep, n)
        return self.center + self.r * np.column_stack((np.cos(a), np.sin(a)))


def fillet_path(waypoints, radius, closed=True):
    """Lines between waypoints with a circular fillet of the given radius at each corner.

    Returns the list of segments in flying order. For a closed circuit the last corner joins the
    last leg back to the first, and the first segment is the line leaving that corner.
    Raises ValueError when a leg is too short for the fillets at its two ends.
    """
    w = [np.asarray(p, float) for p in waypoints]
    n = len(w)
    if n < 3:
        raise ValueError('need at least three waypoints')
    corners = range(n) if closed else range(1, n - 1)

    fil = {}
    for i in corners:
        prev, cur, nxt = w[i - 1], w[i], w[(i + 1) % n]
        q0, q1 = unit(cur - prev), unit(nxt - cur)
        varrho = np.arccos(np.clip(-np.dot(q0, q1), -1, 1))     # interior angle at the corner
        if varrho < np.radians(5):
            raise ValueError(f'turn at waypoint {i} is nearly a reversal')
        if abs(np.pi - varrho) < 1e-6:                           # straight through: no fillet
            fil[i] = None
            continue
        back = radius / np.tan(varrho / 2)
        z1, z2 = cur - back * q0, cur + back * q1
        c = cur - radius / np.sin(varrho / 2) * unit(q0 - q1)
        lam = 1 if q0[0] * q1[1] - q0[1] * q1[0] > 0 else -1
        fil[i] = (z1, z2, c, lam, q1, back)

    def leg(i, j):                     # line from corner i to corner j
        a = fil[i][1] if fil.get(i) else w[i]
        b = fil[j][0] if fil.get(j) else w[j]
        need = (fil[i][5] if fil.get(i) else 0) + (fil[j][5] if fil.get(j) else 0)
        if need > np.linalg.norm(w[j] - w[i]) + 1e-6:
            raise ValueError(f'leg {i}->{j} is {np.linalg.norm(w[j] - w[i]):.0f} m, fillets need {need:.0f} m')
        return Line(a, b)

    segs = []
    order = list(range(n)) if closed else list(range(n - 1))
    for k, i in enumerate(order):
        j = (i + 1) % n
        segs.append(leg(i, j))
        if fil.get(j) and (closed or j < n - 1):
            z1, z2, c, lam, q1, _ = fil[j]
            segs.append(Arc(c, radius, lam, z1, z2, q1))
    return segs


def turn_radius(cfg):
    """Fillet radius from a config: an explicit guidance.turn_radius, or sized for the design wind."""
    g, a = cfg['guidance'], cfg['aircraft']
    if 'turn_radius' in g:
        return float(g['turn_radius'])
    vg = a['cruise_airspeed'] + g['design_wind']
    return float(np.ceil(vg ** 2 / (9.81 * np.tan(np.radians(g['plan_bank'])))))


def sample_path(segs, n=60):
    return np.vstack([s.sample(n) for s in segs])


def distance_to_path(p, segs):
    """Unsigned distance from p to the nearest point of any segment (for scoring, not guidance)."""
    p = np.asarray(p, float)
    best = np.inf
    for s in segs:
        if isinstance(s, Line):
            t = np.clip(np.dot(p - s.start, s.q), 0, s.length)
            best = min(best, np.linalg.norm(p - (s.start + t * s.q)))
        else:
            d = p - s.center
            ang = np.arctan2(d[1], d[0])
            a0 = s._angle(s.start)
            rel = ((ang - a0) * s.lam) % (2 * np.pi)
            if rel <= s.sweep:
                best = min(best, abs(np.linalg.norm(d) - s.r))
            else:
                best = min(best, np.linalg.norm(p - s.start), np.linalg.norm(p - s.end))
    return float(best)
