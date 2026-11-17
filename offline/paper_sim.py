"""Reproduce the paper's simulations (Section 4) using its voltage model (Eq. 8).

Scenario 1: fixed-time convergence from 3 initial poses, no disturbances (Figs. 3-5).
Scenario 2: disturbances on both channels from t=5 s and t=10 s (Figs. 6-10).

Usage:  python3 offline/paper_sim.py            -> figures in results/paper_sim/
"""
import math
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

import sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from fxt_asmc_controller.core import (FxTASMC, FxTASMCParams, KinematicGains,  # noqa: E402
                                      kinematic_control, posture_error)

OUT = os.path.join(ROOT, "results", "paper_sim")

# ---------------------------------------------------------------------------
# Plant: paper Eq. (8) with d = 0. Physical values of the paper's prototype
# (their ref. [14]) are not given; these are assumed. Because u_eq cancels the
# nominal model exactly, the error dynamics do not depend on them, only the
# voltage levels do.
# ---------------------------------------------------------------------------
PLANT = dict(m=2.0, I=0.05, r=0.05, b=0.15, k_motor1=0.05, k_motor2=0.05)


def f_m(v, P):
    """Eq. 8 drift term (d = 0)."""
    return np.array([-2 * P["k_motor2"] / (P["r"] ** 2 * P["m"]) * v[0],
                     -2 * P["k_motor2"] / P["I"] * (P["b"] / P["r"]) ** 2 * v[1]])


def g_m(P):
    """Eq. 8 input matrix; u = [u_r, u_l] in volts."""
    k1, r, m, b, I = P["k_motor1"], P["r"], P["m"], P["b"], P["I"]
    return np.array([[k1 / (r * m), k1 / (r * m)],
                     [b * k1 / (r * I), -b * k1 / (r * I)]])


# ---------------------------------------------------------------------------
# Reference: circle centred at (0, 1), radius 1, starting at the origin heading +x
# ---------------------------------------------------------------------------
R_CIRC, W_D = 1.0, 0.3            # radius [m], angular rate [rad/s]  -> v_d = 0.3 m/s


def reference(t):
    th = W_D * t
    q_d = np.array([R_CIRC * math.sin(th), R_CIRC * (1 - math.cos(th)), th])
    return q_d, R_CIRC * W_D, W_D


def disturbance_s2(t, rng):
    """Fig. 6: step of ~1 plus uniform noise of +-0.5, on channel 1 from 5 s, channel 2 from 10 s."""
    d = np.zeros(2)
    if t >= 5.0:
        d[0] = 1.0 + rng.uniform(-0.5, 0.5)
    if t >= 10.0:
        d[1] = 1.0 + rng.uniform(-0.5, 0.5)
    return d


def simulate(q0, T=20.0, dt=1e-4, disturb=None, seed=0, log_every=20):
    rng = np.random.default_rng(seed)
    kin = KinematicGains()
    ctl = FxTASMC(FxTASMCParams())
    P = PLANT
    G = g_m(P)

    q = np.array(q0, float)
    v = np.zeros(2)                       # robot starts at rest
    v_c_prev = None
    log = {k: [] for k in ("t", "q", "qd", "ep", "e", "u", "Gamma", "D")}

    for k in range(int(round(T / dt)) + 1):
        t = k * dt
        q_d, v_d, w_d = reference(t)
        e_p = posture_error(q, q_d)
        v_c = kinematic_control(e_p, v_d, w_d, kin)
        v_c_dot = np.zeros(2) if v_c_prev is None else (v_c - v_c_prev) / dt
        v_c_prev = v_c

        u = ctl.step(v_c, v_c_dot, v, f_m(v, P), G, dt)
        D = disturb(t, rng) if disturb else np.zeros(2)

        if k % log_every == 0:
            for key, val in (("t", t), ("q", q.copy()), ("qd", q_d), ("ep", e_p),
                             ("e", ctl.last["e"]), ("u", u), ("Gamma", ctl.last["Gamma"]), ("D", D)):
                log[key].append(val)

        # plant integration (explicit Euler)
        v_dot = f_m(v, P) + G @ u + D
        q = q + dt * np.array([v[0] * math.cos(q[2]), v[0] * math.sin(q[2]), v[1]])
        v = v + dt * v_dot

    return {k: np.array(val) for k, val in log.items()}


def settle_time(t, err, tol):
    """Last time the error norm is above tol."""
    bad = np.where(np.linalg.norm(err, axis=1) > tol)[0]
    return 0.0 if len(bad) == 0 else t[min(bad[-1] + 1, len(t) - 1)]


# ---------------------------------------------------------------------------
def scenario1():
    poses = [((0.5, -0.5, 0.0), "q(0)=[0.5, -0.5, 0]", "b"),
             ((-0.5, 1.0, 0.0), "q(0)=[-0.5, 1, 0]", "r"),
             ((0.0, 0.5, math.pi / 4), "q(0)=[0, 0.5, π/4]", "k")]
    runs = [(simulate(q0), lab, c) for q0, lab, c in poses]

    fig, ax = plt.subplots(figsize=(6, 5))
    ax.plot(runs[0][0]["qd"][:, 0], runs[0][0]["qd"][:, 1], color="#1f77b4", lw=3, alpha=.35, label="Desired")
    for L, lab, c in runs:
        ax.plot(L["q"][:, 0], L["q"][:, 1], c, lw=1.2, label=lab)
    ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_title("Scenario 1: trajectories (cf. Fig. 3)")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, "s1_trajectories.png"), dpi=130); plt.close(fig)

    _err_plots(runs, "ep", ["e_x [m]", "e_y [m]", "e_φ [rad]"], "Scenario 1: posture errors (cf. Fig. 4)", "s1_posture_errors.png")
    _err_plots(runs, "e", ["e_v [m/s]", "e_ω [rad/s]"], "Scenario 1: velocity errors (cf. Fig. 5)", "s1_velocity_errors.png", xmax=1.0)
    _err_plots(runs, "u", ["u_r [V]", "u_l [V]"], "Scenario 1: control voltages", "s1_control.png", xmax=2.0)

    print("Scenario 1 (posture-error settling to |e_p|<0.02, velocity-error settling to |e|<0.02):")
    for L, lab, _ in runs:
        print(f"  {lab:22s} posture {settle_time(L['t'], L['ep'], 0.02):5.2f} s   "
              f"velocity {settle_time(L['t'], L['e'], 0.02):5.2f} s   max|u| {np.abs(L['u']).max():7.1f} V")


def scenario2():
    L = simulate((0.3, -0.5, 0.0), disturb=disturbance_s2)
    runs = [(L, "FxT-ASMC", "b")]
    _err_plots(runs, "D", ["D_m1", "D_m2"], "Scenario 2: disturbances (cf. Fig. 6)", "s2_disturbances.png")
    _err_plots(runs, "ep", ["e_x [m]", "e_y [m]", "e_φ [rad]"], "Scenario 2: posture errors (cf. Fig. 7)", "s2_posture_errors.png")
    _err_plots(runs, "e", ["e_v [m/s]", "e_ω [rad/s]"], "Scenario 2: velocity errors (cf. Fig. 8)", "s2_velocity_errors.png")
    _err_plots(runs, "u", ["u_r [V]", "u_l [V]"], "Scenario 2: control voltages (cf. Fig. 9)", "s2_control.png")
    _err_plots(runs, "Gamma", ["Γ̂_1", "Γ̂_2"], "Scenario 2: adaptive gains (cf. Fig. 10)", "s2_adaptive_gains.png")
    t = L["t"]
    for name, t0 in (("after 5 s", 5.0), ("after 10 s", 10.0)):
        m = (t > t0 + 0.5) & (t < t0 + 5)
        print(f"Scenario 2 {name}: max|e_p| {np.abs(L['ep'][m]).max(axis=0)}, max|e| {np.abs(L['e'][m]).max(axis=0)}")
    print(f"  final Gamma = {L['Gamma'][-1]}")


def _err_plots(runs, key, labels, title, fname, xmax=None):
    n = len(labels)
    fig, axs = plt.subplots(n, 1, figsize=(7, 1.9 * n + .6), sharex=True)
    axs = np.atleast_1d(axs)
    for i, ax in enumerate(axs):
        for L, lab, c in runs:
            ax.plot(L["t"], L[key][:, i], c, lw=1, label=lab)
        ax.set_ylabel(labels[i]); ax.grid(alpha=.3)
        if xmax:
            ax.set_xlim(0, xmax)
    axs[0].legend(fontsize=8, loc="upper right"); axs[0].set_title(title)
    axs[-1].set_xlabel("t [s]")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, fname), dpi=130); plt.close(fig)


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    scenario1()
    scenario2()
