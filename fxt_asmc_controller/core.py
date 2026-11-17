"""Core of the FxT-ASMC trajectory-tracking controller (Moudoud & Aissaoui, 2024).

Pure Python/numpy, with no ROS dependency, so the same code drives the offline
paper reproduction and the ROS 2 node.

Equation numbers refer to the paper.
"""
import math
from dataclasses import dataclass

import numpy as np


def sig(x, p):
    """sig^p(x) = |x|^p * sign(x), element-wise."""
    return np.sign(x) * np.abs(x) ** p


def wrap_angle(a):
    return (a + math.pi) % (2.0 * math.pi) - math.pi


def limit_cmd(u, v_max, w_max, wheel_max, half_track):
    """Limit a (v, w) command to what a differential drive can execute.

    First clip v and w to their own limits, then, if a wheel would exceed
    wheel_max (|v| + half_track*|w| > wheel_max), scale v and w down together.
    Scaling both keeps the path curvature w/v. The real Burger rejects wheel
    velocity goals above its limit instead of clipping them, so infeasible
    (v, w) pairs must never be sent.
    Returns (limited command, True if anything was changed).
    """
    v = min(max(u[0], -v_max), v_max)
    w = min(max(u[1], -w_max), w_max)
    wheel = abs(v) + half_track * abs(w)
    if wheel > wheel_max * (1.0 + 1e-9):     # tolerance: an already-limited command passes unchanged
        s = wheel_max / wheel
        v, w = v * s, w * s
    out = np.array([v, w])
    return out, bool(np.any(np.abs(out - np.asarray(u, float)) > 1e-9))


# ---------------------------------------------------------------------------
# Outer loop: kinematic controller (Eq. 36)
# ---------------------------------------------------------------------------
@dataclass
class KinematicGains:
    kx: float = 10.0
    ky: float = 10.0
    kphi: float = 7.0


def posture_error(q, q_d):
    """e_p = R(phi) (q_d - q), expressed in the robot frame."""
    x, y, phi = q
    dx, dy = q_d[0] - x, q_d[1] - y
    c, s = math.cos(phi), math.sin(phi)
    return np.array([c * dx + s * dy, -s * dx + c * dy, wrap_angle(q_d[2] - phi)])


def kinematic_control(e_p, v_d, w_d, g: KinematicGains):
    """Eq. (36): desired velocities v_c = [v_c, w_c]."""
    ex, ey, ephi = e_p
    v_c = v_d * math.cos(ephi) + g.kx * ex
    w_c = w_d + v_d * g.ky * ey + v_d * g.kphi * math.sin(ephi)
    return np.array([v_c, w_c])


# ---------------------------------------------------------------------------
# Inner loop: fixed-time adaptive sliding mode controller (Eq. 11-16)
# ---------------------------------------------------------------------------
@dataclass
class FxTASMCParams:
    lam1: tuple = (60.0, 60.0)    # lambda_1 = diag(...)
    lam2: tuple = (60.0, 60.0)    # lambda_2 = diag(...)
    beta: float = 1.5             # > 1
    delta: float = 0.3            # in (0, 1/e)
    a: float = 1.7                # > 1   (Table 1 lists 0.7: swapped, see docs/design.md)
    b: float = 0.7                # in (0,1) (Table 1 lists 1.7)
    Ka: tuple = (40.0, 40.0)
    Kb: tuple = (40.0, 40.0)
    eps: tuple = (0.05, 0.05)     # epsilon_i
    xi: tuple = (2.1, 2.1)        # xi_i
    eta: tuple = (1.1, 1.1)       # eta_i
    k_adapt0: float = 100.0       # "k0" in Eq. 16
    k_adapt1: float = 100.0       # "k1" in Eq. 16 (not the motor constant!)
    use_sgn: bool = True          # include Gamma*sgn(sigma) term


class FxTASMC:
    """Velocity-tracking FxT-ASMC for a plant  dv/dt = f0(v) + g0(v) u + D."""

    def __init__(self, p: FxTASMCParams):
        self.p = p
        d = p.delta
        self.eps1 = 1.0 - d
        self.eps2 = 2.0 - d
        den = self.eps1 - d * math.log(d)
        self.kappa1 = (-1.0 - math.log(d)) / den                 # Eq. 12
        self.kappa2 = d ** (2.0 * (self.eps1 - 1.0)) / den
        self.lam1 = np.array(p.lam1, float)
        self.lam2 = np.array(p.lam2, float)
        self.Ka = np.array(p.Ka, float)
        self.Kb = np.array(p.Kb, float)
        self.eps = np.array(p.eps, float)
        self.xi = np.array(p.xi, float)
        self.eta = np.array(p.eta, float)
        self.reset()

    def reset(self):
        self.Theta = None                 # initialised on first call: Theta(0) = -e(0)
        self.gam0 = np.zeros(2)           # gamma_hat_i0
        self.gam1 = np.zeros(2)           # gamma_hat_i1
        self.last = {}

    def H(self, e):
        """Eq. 12, element-wise."""
        ae = np.abs(e)
        d = self.p.delta
        outer = sig(e, self.eps1)
        inner = self.kappa1 * sig(e, self.eps2) + self.kappa2 * d ** ae * e
        return np.where(ae >= d, outer, inner)

    def theta_dot(self, e):
        return self.lam1 * self.H(e) + self.lam2 * sig(e, self.p.beta)   # Eq. 11

    def step(self, v_c, v_c_dot, v, f0, g0, dt):
        """One control step.

        v_c, v_c_dot : commanded velocity [v, w] and its time derivative
        v            : measured velocity [v, w]
        f0, g0       : nominal model terms evaluated at v (2-vector, 2x2 matrix)
        dt           : step used to integrate Theta and the adaptive law
        Returns the control u (2-vector).
        """
        p = self.p
        e = v_c - v
        if self.Theta is None:
            self.Theta = -e.copy()
        sigma = e + self.Theta
        th_dot = self.theta_dot(e)

        abs_s = np.abs(sigma)
        # Eq. 14 (exponent clipped only to avoid floating-point overflow; no effect on the value)
        Ka_s = self.Ka / (1.0 + np.exp(np.clip(-self.eta * (abs_s - self.eps), -50.0, 50.0)))
        Kb_s = self.Kb / (1.0 + np.exp(np.clip(self.xi * (abs_s - self.eps), -50.0, 50.0)))
        Gamma = self.gam0 + self.gam1 * np.abs(v)                         # Eq. 15

        g_inv = np.linalg.inv(g0)
        u_eq = g_inv @ (v_c_dot + th_dot - f0)                            # Eq. 13
        sw = Ka_s * sig(sigma, p.a) + Kb_s * sig(sigma, p.b)
        if p.use_sgn:
            sw = sw + Gamma * np.sign(sigma)
        u_sw = g_inv @ sw
        u = u_eq + u_sw

        # integrate internal states. Eq. 16 is a first-order filter; its exact
        # discrete update stays stable for any k*dt (explicit Euler needs k*dt < 2,
        # which the paper's k=100 violates at a 30 Hz control rate).
        self._saved = (self.Theta.copy(), self.gam0.copy(), self.gam1.copy())
        self.Theta = self.Theta + dt * th_dot
        a0 = 1.0 - math.exp(-p.k_adapt0 * dt)
        a1 = 1.0 - math.exp(-p.k_adapt1 * dt)
        self.gam0 = self.gam0 + a0 * (abs_s - self.gam0)                  # Eq. 16
        self.gam1 = self.gam1 + a1 * (abs_s * np.abs(v) - self.gam1)

        self.last = dict(e=e, sigma=sigma, Gamma=Gamma, u_eq=u_eq, u_sw=u_sw)
        return u

    def hold(self):
        """Anti-windup: undo the last step's integration (call when u was limited)."""
        self.Theta, self.gam0, self.gam1 = self._saved


# ---------------------------------------------------------------------------
# Baseline: classical adaptive sliding mode controller, C-ASMC (Eq. 33-35)
# ---------------------------------------------------------------------------
@dataclass
class CASMCParams:
    lam: tuple = (60.0, 60.0)     # lambda = diag(...), PI sliding surface (Eq. 33)
    beta: tuple = (20.0, 20.0)    # beta = diag(...), linear reaching term (Eq. 35)
    alpha1: float = 0.01          # adaptive law (Eq. 34)
    alpha2: float = 1.0


class CASMC:
    """Velocity-tracking C-ASMC, same interface as FxTASMC.

    sigma = e + lam * int(e) dt                              (Eq. 33)
    alpha1 dGamma/dt + alpha2 Gamma = |sigma|                (Eq. 34)
    u = g0^-1 [v_c_dot + lam e - f0 + beta sigma + Gamma sgn(sigma)]   (Eq. 35)
    """

    def __init__(self, p: CASMCParams):
        self.p = p
        self.lam = np.array(p.lam, float)
        self.beta = np.array(p.beta, float)
        self.reset()

    def reset(self):
        self.I = None                     # int(e) dt, initialised so that sigma(0) = 0
        self.Gamma = np.zeros(2)
        self.last = {}

    def step(self, v_c, v_c_dot, v, f0, g0, dt):
        p = self.p
        e = v_c - v
        if self.I is None:
            self.I = -e / self.lam
        sigma = e + self.lam * self.I
        Gamma = self.Gamma.copy()

        g_inv = np.linalg.inv(g0)
        u_eq = g_inv @ (v_c_dot + self.lam * e - f0)
        u_sw = g_inv @ (self.beta * sigma + Gamma * np.sign(sigma))

        # Eq. 34 is a first-order filter of |sigma| (time constant alpha1/alpha2):
        # exact discrete update, as for Eq. 16
        self._saved = (self.I.copy(), self.Gamma.copy())
        self.I = self.I + dt * e
        a = 1.0 - math.exp(-p.alpha2 / p.alpha1 * dt)
        self.Gamma = self.Gamma + a * (np.abs(sigma) / p.alpha2 - self.Gamma)

        self.last = dict(e=e, sigma=sigma, Gamma=Gamma, u_eq=u_eq, u_sw=u_sw)
        return u_eq + u_sw

    def hold(self):
        """Anti-windup: undo the last step's integration (call when u was limited)."""
        self.I, self.Gamma = self._saved
