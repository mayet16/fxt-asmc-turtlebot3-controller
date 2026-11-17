"""Offline model of the controller on the TurtleBot3 Burger (option b').

The controller output is a velocity command (/cmd_vel) instead of a voltage, so the
inner FxT-ASMC uses the nominal plant
    dv/dt = (u - v)/tau   ->   f0 = -v/tau,  g0 = diag(1/tau)
with tau identified by the Gazebo step test.

The "true" plant below imitates Gazebo's DiffDrive instead: a fast first-order
response, the 1 m/s^2 linear-acceleration limit, odometry at 30 Hz with a
one-sample delay and a little noise. The gap between the nominal and true plant
acts as a disturbance the controller has to handle.

Usage:
    python3 offline/burger_sim.py           # tune gains, then make figures in results/burger_sim/
"""
import itertools
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from fxt_asmc_controller.core import (CASMC, CASMCParams, FxTASMC, FxTASMCParams,  # noqa: E402
                                      KinematicGains, kinematic_control, posture_error)

OUT = os.path.join(ROOT, "results", "burger_sim")

# --- Burger --------------------------------------------------------------------------
V_MAX, W_MAX = 0.22, 2.84          # [m/s], [rad/s]  (Burger specification)
TAU_NOM = (0.13, 0.05)             # nominal tau_v, tau_w used by the controller (step test)
TAU_TRUE = (0.03, 0.03)            # fast response of the simulated wheels
A_MAX = 1.0                        # DiffDrive max_linear_acceleration [m/s^2]
DT_CTRL = 1.0 / 30.0               # controller period = odometry period
N_SUB = 20                         # physics sub-steps per control step
NOISE = (0.002, 0.01)              # odometry velocity noise std [m/s], [rad/s]

# --- Reference: circle centred at (0, R), starting at the origin heading +x -----------
R_CIRC, V_D = 1.0, 0.15
W_D = V_D / R_CIRC

# Initial poses relative to the reference start (paper's experiment E1)
STARTS = [(-0.3, 0.1, 0.0), (-0.3, 0.4, 0.0), (0.3, -0.4, 0.0)]


def reference(t):
    th = W_D * t
    return np.array([R_CIRC * math.sin(th), R_CIRC * (1 - math.cos(th)), th]), V_D, W_D


def clip_cmd(u):
    return np.array([np.clip(u[0], -V_MAX, V_MAX), np.clip(u[1], -W_MAX, W_MAX)])


def simulate(kin, inner, q0, T=40.0, ideal_inner=False, disturb=None, seed=1, bypass=False):
    """Closed loop on the Burger model.

    kin         : KinematicGains
    inner       : FxTASMCParams, or CASMCParams for the C-ASMC baseline (ignored if ideal_inner)
    ideal_inner : True -> the robot follows v_c exactly (used to tune the outer loop alone)
    bypass      : True -> no inner loop, v_c is sent straight to /cmd_vel (baseline)
    disturb     : f(t) -> 2-vector added to the commanded velocity (robustness tests)
    """
    rng = np.random.default_rng(seed)
    tau_nom = np.array(TAU_NOM)
    ctl = None if (ideal_inner or bypass) else (CASMC(inner) if isinstance(inner, CASMCParams) else FxTASMC(inner))
    q = np.array(q0, float)
    v = np.zeros(2)
    v_meas_prev = np.zeros(2)          # one-sample odometry delay
    v_c_prev = None
    h = DT_CTRL / N_SUB
    log = {k: [] for k in ("t", "q", "qd", "ep", "e", "u", "vc", "v", "Gamma")}

    for k in range(int(round(T / DT_CTRL))):
        t = k * DT_CTRL
        q_d, v_d, w_d = reference(t)
        e_p = posture_error(q, q_d)
        v_c = clip_cmd(kinematic_control(e_p, v_d, w_d, kin))   # feasible velocity command
        v_c_dot = np.zeros(2) if v_c_prev is None else (v_c - v_c_prev) / DT_CTRL
        v_c_prev = v_c
        v_meas = v_meas_prev
        v_meas_prev = v + rng.normal(0.0, NOISE)

        if ideal_inner or bypass:
            u = v_c
        else:
            f0 = -v_meas / tau_nom
            g0 = np.diag(1.0 / tau_nom)
            u = clip_cmd(ctl.step(v_c, v_c_dot, v_meas, f0, g0, DT_CTRL))

        u_applied = u + (disturb(t) if disturb else 0.0)

        log["t"].append(t); log["q"].append(q.copy()); log["qd"].append(q_d); log["ep"].append(e_p)
        log["e"].append(v_c - v_meas); log["u"].append(u); log["vc"].append(v_c); log["v"].append(v.copy())
        log["Gamma"].append(np.zeros(2) if (ideal_inner or bypass) else ctl.last["Gamma"])

        for _ in range(N_SUB):          # physics
            if ideal_inner:
                v = u_applied.copy()
            else:
                acc = (u_applied - v) / np.array(TAU_TRUE)
                acc[0] = np.clip(acc[0], -A_MAX, A_MAX)
                v = v + h * acc
            q = q + h * np.array([v[0] * math.cos(q[2]), v[0] * math.sin(q[2]), v[1]])

    return {k: np.array(val) for k, val in log.items()}


# --- metrics ------------------------------------------------------------------------
def metrics(L, pos_tol=0.02, ang_tol=0.05):
    t, ep = L["t"], L["ep"]
    pos = np.hypot(ep[:, 0], ep[:, 1])
    bad = np.where((pos > pos_tol) | (np.abs(ep[:, 2]) > ang_tol))[0]
    t_conv = t[-1] if len(bad) and bad[-1] == len(t) - 1 else (t[bad[-1] + 1] if len(bad) else 0.0)
    tail = t > t[-1] * 0.5
    du = np.abs(np.diff(L["u"], axis=0))
    return dict(t_conv=t_conv,
                rms_pos=float(np.sqrt(np.mean(pos[tail] ** 2))),
                rms_ang=float(np.sqrt(np.mean(ep[tail, 2] ** 2))),
                chatter_v=float(du[:, 0].mean()), chatter_w=float(du[:, 1].mean()),
                diverged=bool(not np.isfinite(ep).all() or pos[tail].max() > 0.5))


def score(ms):
    """Lower is better: worst-case convergence time, plus steady-state error and chattering."""
    if any(m["diverged"] for m in ms):
        return 1e9
    return (max(m["t_conv"] for m in ms) + 200 * max(m["rms_pos"] for m in ms)
            + 50 * max(m["rms_ang"] for m in ms) + 20 * max(m["chatter_v"] for m in ms)
            + 2 * max(m["chatter_w"] for m in ms))


# --- tuning ---------------------------------------------------------------------------
def tune_outer():
    """Stage 1: choose kx, ky, kphi with a perfect inner loop."""
    best = None
    for kx, ky, kphi in itertools.product((0.5, 1, 2, 3), (5, 10, 25, 50), (2, 4, 7, 10)):
        kin = KinematicGains(kx, ky, kphi)
        ms = [metrics(simulate(kin, None, q0, ideal_inner=True)) for q0 in STARTS]
        s = score(ms)
        if best is None or s < best[0]:
            best = (s, kin, ms)
    return best


def inner_params(lam, Ka, Kb):
    return FxTASMCParams(lam1=(lam, lam), lam2=(lam, lam), Ka=(Ka, Ka), Kb=(Kb, Kb))


def tune_inner(kin):
    """Stage 2: choose lambda, Ka, Kb with the chosen outer gains on the full Burger model."""
    results = []
    for lam, Ka, Kb in itertools.product((2, 5, 10, 20, 30), (1, 5, 10, 20), (0.5, 1, 3, 10)):
        ms = [metrics(simulate(kin, inner_params(lam, Ka, Kb), q0)) for q0 in STARTS]
        results.append((score(ms), lam, Ka, Kb, ms))
    results.sort(key=lambda r: r[0])
    return results


# --- figures ------------------------------------------------------------------------
def plot_runs(runs, prefix, title):
    fig, ax = plt.subplots(figsize=(5.5, 5))
    ax.plot(runs[0][0]["qd"][:, 0], runs[0][0]["qd"][:, 1], color="#1f77b4", lw=3, alpha=.35, label="reference")
    for L, lab, c in runs:
        ax.plot(L["q"][:, 0], L["q"][:, 1], c, lw=1.1, label=lab)
    ax.set_aspect("equal"); ax.grid(alpha=.3); ax.legend(fontsize=7)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]"); ax.set_title(title, fontsize=10)
    fig.tight_layout(); fig.savefig(os.path.join(OUT, prefix + "_trajectory.png"), dpi=130); plt.close(fig)

    panels = [("ep", 0, "e_x [m]"), ("ep", 1, "e_y [m]"), ("ep", 2, "e_φ [rad]"),
              ("e", 0, "e_v [m/s]"), ("e", 1, "e_ω [rad/s]"), ("u", 0, "cmd v [m/s]"), ("u", 1, "cmd ω [rad/s]")]
    fig, axs = plt.subplots(len(panels), 1, figsize=(7, 11), sharex=True)
    for ax, (key, i, lab) in zip(axs, panels):
        for L, name, c in runs:
            ax.plot(L["t"], L[key][:, i], c, lw=.9, label=name)
        ax.set_ylabel(lab, fontsize=8); ax.grid(alpha=.3)
    axs[0].legend(fontsize=7, loc="upper right"); axs[0].set_title(title, fontsize=10); axs[-1].set_xlabel("t [s]")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, prefix + "_signals.png"), dpi=120); plt.close(fig)


def report(name, ms):
    print(f"  {name}")
    for q0, m in zip(STARTS, ms):
        print(f"    start {q0}: converged {m['t_conv']:5.1f} s | rms pos {m['rms_pos']*1000:5.1f} mm | "
              f"rms angle {m['rms_ang']:.3f} rad | Δu_v {m['chatter_v']:.4f} | Δu_ω {m['chatter_w']:.4f}"
              + ("  DIVERGED" if m["diverged"] else ""))


if __name__ == "__main__":
    os.makedirs(OUT, exist_ok=True)
    colors = ("b", "r", "k")

    paper_kin, paper_inner = KinematicGains(), FxTASMCParams()
    print("Paper gains on the Burger model (30 Hz):")
    paper_runs = [simulate(paper_kin, paper_inner, q0) for q0 in STARTS]
    report("kx,ky,kphi=10,10,7 | lambda=60 Ka=Kb=40", [metrics(L) for L in paper_runs])
    plot_runs([(L, f"start {q0}", c) for L, q0, c in zip(paper_runs, STARTS, colors)],
              "paper_gains", "Paper gains on the Burger (30 Hz)")

    print("\nStage 1: outer-loop tuning (perfect inner loop)...")
    _, kin, ms = tune_outer()
    report(f"best kx,ky,kphi = {kin.kx}, {kin.ky}, {kin.kphi}", ms)

    print("\nStage 2: inner-loop tuning (full Burger model)...")
    ranked = tune_inner(kin)
    for s, lam, Ka, Kb, ms in ranked[:5]:
        print(f"  score {s:7.2f}  lambda={lam} Ka={Ka} Kb={Kb}")
    _, lam, Ka, Kb, ms = ranked[0]
    report(f"chosen lambda={lam}, Ka={Ka}, Kb={Kb}", ms)

    tuned_runs = [simulate(kin, inner_params(lam, Ka, Kb), q0) for q0 in STARTS]
    plot_runs([(L, f"start {q0}", c) for L, q0, c in zip(tuned_runs, STARTS, colors)],
              "tuned_gains", f"Tuned: κ=({kin.kx},{kin.ky},{kin.kphi}) λ={lam} Ka={Ka} Kb={Kb}")

    # robustness check: velocity disturbances from t=10 s (v) and t=20 s (ω)
    rng = None

    def dist(t):
        return np.array([0.03 + 0.01 * rng.uniform(-1, 1) if t >= 10 else 0.0,
                         0.3 + 0.1 * rng.uniform(-1, 1) if t >= 20 else 0.0])

    rng = np.random.default_rng(7)
    Ld = simulate(kin, inner_params(lam, Ka, Kb), STARTS[0], disturb=dist)
    rng = np.random.default_rng(7)
    Lb = simulate(kin, None, STARTS[0], disturb=dist, bypass=True)
    report("FxT-ASMC with disturbances (v from 10 s, ω from 20 s)", [metrics(Ld)])
    report("NO inner loop (v_c sent directly) with the same disturbances", [metrics(Lb)])
    plot_runs([(Ld, "FxT-ASMC (cascade)", "b"), (Lb, "kinematic only (no inner loop)", "r")],
              "tuned_disturbance", "Velocity disturbances (v: 10 s, ω: 20 s)")
    print(f"\nFigures in {OUT}")
