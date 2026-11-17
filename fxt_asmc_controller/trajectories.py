"""Reference trajectories and SE(2) helpers.

Every trajectory is defined in its own frame F and starts at the origin of F.
reference(t) returns (q_d, v_d, w_d) with q_d = [x_d, y_d, phi_d] in F.
Circle and FigureEight are periodic (lap_time); make_trajectory() wraps them in
FiniteTrajectory, which runs a whole number of laps from rest to rest.
"""
import math

import numpy as np


class Circle:
    """Circle of radius R centred at (0, R): starts at the origin heading +x, turns left."""

    def __init__(self, radius=1.0, v_ref=0.15):
        self.R, self.v = radius, v_ref
        self.w = v_ref / radius
        self.lap_time = 2.0 * math.pi * radius / v_ref

    def __call__(self, t):
        th = self.w * t
        return np.array([self.R * math.sin(th), self.R * (1.0 - math.cos(th)), th]), self.v, self.w


class FigureEight:
    """Lissajous figure-eight x = A sin(Ωt), y = (A/2) sin(2Ωt), starting at the origin.

    Ω is chosen so that the peak speed (A·Ω·√2, at the crossing point) equals v_ref.
    """

    def __init__(self, size=1.0, v_ref=0.15):
        self.A = size
        self.W = v_ref / (size * math.sqrt(2.0))
        self.lap_time = 2.0 * math.pi / self.W

    def __call__(self, t):
        A, W = self.A, self.W
        s, c = math.sin(W * t), math.cos(W * t)
        s2, c2 = math.sin(2 * W * t), math.cos(2 * W * t)
        x, y = A * s, 0.5 * A * s2
        dx, dy = A * W * c, A * W * c2
        ddx, ddy = -A * W * W * s, -2.0 * A * W * W * s2
        v = math.hypot(dx, dy)
        w = (dx * ddy - dy * ddx) / max(v * v, 1e-9)
        return np.array([x, y, math.atan2(dy, dx)]), v, w


class FiniteTrajectory:
    """A whole number of laps of a periodic path, from rest to rest.

    The path is followed in a warped time tau(t) with d(tau)/dt = g(t): g rises smoothly
    (half cosine) from 0 to 1 over ramp_time, stays at 1, and falls back to 0 over the
    last ramp_time. The path itself is unchanged; only the speed along it is scaled,
    v_d = g·v_nominal and w_d = g·w_nominal. Each ramp loses ramp_time/2 of path time,
    so the reference ends at end_time = laps·lap_time + ramp_time, exactly at its start
    point (closed path), and stays there with v_d = w_d = 0.
    """

    def __init__(self, base, laps=1.0, ramp_time=2.0):
        self.base = base
        self.tau_end = laps * base.lap_time
        self.ramp = max(0.0, min(ramp_time, self.tau_end))
        self.end_time = self.tau_end + self.ramp

    def _tau_and_g(self, t):
        r, T = self.ramp, self.end_time
        if t <= 0.0:
            return 0.0, 0.0
        if t >= T:
            return self.tau_end, 0.0
        if r <= 0.0:
            return t, 1.0
        if t < r:                                    # speed-up: g = (1 - cos(pi t/r))/2
            return 0.5 * (t - r / math.pi * math.sin(math.pi * t / r)), \
                0.5 * (1.0 - math.cos(math.pi * t / r))
        if t > T - r:                                # slow-down, mirror image of the speed-up
            s = T - t
            return self.tau_end - 0.5 * (s - r / math.pi * math.sin(math.pi * s / r)), \
                0.5 * (1.0 - math.cos(math.pi * s / r))
        return t - 0.5 * r, 1.0

    def __call__(self, t):
        tau, g = self._tau_and_g(t)
        q, v, w = self.base(tau)
        return q, g * v, g * w


def make_trajectory(name, size, v_ref, laps=1.0, ramp_time=2.0):
    if name == 'circle':
        base = Circle(size, v_ref)
    elif name in ('eight', 'figure_eight'):
        base = FigureEight(size, v_ref)
    else:
        raise ValueError(f'unknown trajectory {name!r} (use circle or eight)')
    return FiniteTrajectory(base, laps, ramp_time)


# --- SE(2) poses [x, y, phi] --------------------------------------------------------------
def compose(a, b):
    """a ∘ b: pose b expressed in frame a, returned in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
                     math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])
