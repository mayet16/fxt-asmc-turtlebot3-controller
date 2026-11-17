"""Reference trajectories and SE(2) helpers.

Every trajectory is defined in its own frame F and starts at the origin of F.
reference(t) returns (q_d, v_d, w_d) with q_d = [x_d, y_d, phi_d] in F.
"""
import math

import numpy as np


class Circle:
    """Circle of radius R centred at (0, R): starts at the origin heading +x, turns left."""

    def __init__(self, radius=1.0, v_ref=0.15):
        self.R, self.v = radius, v_ref
        self.w = v_ref / radius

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


def make_trajectory(name, size, v_ref):
    if name == 'circle':
        return Circle(size, v_ref)
    if name in ('eight', 'figure_eight'):
        return FigureEight(size, v_ref)
    raise ValueError(f'unknown trajectory {name!r} (use circle or eight)')


# --- SE(2) poses [x, y, phi] --------------------------------------------------------------
def compose(a, b):
    """a ∘ b: pose b expressed in frame a, returned in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1],
                     math.atan2(math.sin(a[2] + b[2]), math.cos(a[2] + b[2]))])


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return np.array([-c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]])
