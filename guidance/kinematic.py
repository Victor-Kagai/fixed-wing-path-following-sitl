"""Small kinematic aircraft for checking the guidance offline before SITL.

Coordinated turn, constant airspeed, first-order bank response, steady wind:
    psi_dot = g tan(phi) / Va,  phi_dot = (phi_cmd - phi) / tau,  p_dot = Va [cos psi, sin psi] + wind
"""
import numpy as np

from .follower import G


def simulate(follower, p0, psi0, va=22.0, wind=(0.0, 0.0), tau=0.5, dt=0.05, t_end=600.0):
    p = np.array(p0, float)
    psi, phi = float(psi0), 0.0
    wind = np.asarray(wind, float)
    rows = []
    for k in range(int(t_end / dt)):
        v = va * np.array([np.cos(psi), np.sin(psi)]) + wind
        out = follower.update(p, v)
        rows.append((k * dt, p[0], p[1], phi, out['bank_cmd'], out['xtrack'], out['seg'], out['lap']))
        if follower.done:
            break
        phi += (out['bank_cmd'] - phi) / tau * dt
        psi += G * np.tan(phi) / va * dt
        p = p + v * dt
    return np.array(rows)
