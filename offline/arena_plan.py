"""Floor layout for the real-robot runs.

The controller places the reference so that the robot's pose at start-up is
q0 = (start_x, start_y, start_yaw) relative to the reference start. On the lab floor
this means: tape the reference start point O once (with an arrow for the reference's
initial heading), and before each run put the robot at its start offset from O.
The reference path then lands on the same patch of floor for every run.

This script draws the reference and robot paths of the Gazebo simulation runs in that
frame (they are logged in it already), the robot start marks, and the area to keep clear.

    python3 offline/arena_plan.py            # large arena: results/arena/arena_plan.png, .txt
    python3 offline/arena_plan.py small      # small lab arena (4 x 5 ft): arena_plan_small.png, .txt

It also lists points along each reference path, measured from O, so the path can be
marked on the floor with tape dots. The robot then visibly drives over them.
"""
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, ROOT)
from fxt_asmc_controller.plot_results import load  # noqa: E402
from fxt_asmc_controller.trajectories import make_trajectory  # noqa: E402

RES = os.path.join(ROOT, "results")
OUT = os.path.join(RES, "arena")
MARGIN = 0.25          # robot half-width (0.09 m) + odometry drift + safety [m]
SMALL_MARGIN = 0.15    # small arena: the robot's half-length is about 0.1 m

# start offsets used in the lab (x ahead of O, y to the left of O, yaw) and the Gazebo runs
# that show each layout's footprint
LAYOUTS_SMALL = {
    "circle, size 0.35 m": dict(
        traj="circle", size=0.35,
        starts={"A": (-0.15, 0.05, 0.0), "C": (0.15, -0.15, 0.0), "D": (0.0, 0.2, math.pi / 4),
                "E": (-0.15, 0.15, 0.0)},
        runs=["G_small_circle_A", "G_small_circle_C", "G_small_circle_D", "G_small_circle_dist_fxt",
              "G_small_circle_dist_kin", "G_small_circle_casmc", "G_small_circle_fxt_E"]),
    "figure-eight, size 0.5 m": dict(
        traj="eight", size=0.5,
        starts={"A": (-0.15, 0.05, 0.0), "E": (-0.15, 0.15, 0.0)},
        runs=["G_small_eight", "G_small_eight_dist_fxt", "G_small_eight_dist_kin"]),
}

LAYOUTS = {
    "circle, size 1 m": dict(
        traj="circle", size=1.0,
        starts={"A": (-0.3, 0.1, 0.0), "B": (-0.3, 0.4, 0.0), "C": (0.3, -0.4, 0.0),
                "D": (0.0, 0.5, math.pi / 4), "E": (-0.3, 0.3, 0.0)},
        runs=["S1_a", "S1_b", "S1_c", "S1_d", "dist_fxt", "dist_kin", "S4_tau_x3", "S4_tau_div3",
              "S5_circle_fxt", "S5_circle_casmc"]),
    "figure-eight, size 1 m": dict(
        traj="eight", size=1.0,
        starts={"A": (-0.3, 0.1, 0.0), "E": (-0.3, 0.3, 0.0)},
        runs=["S3_eight", "S3_eight_dist_fxt", "S3_eight_dist_kin", "S5_eight_fxt", "S5_eight_casmc"]),
}


def ref_extent(name, size, starts, v_ref=0.15):
    traj = make_trajectory(name, size, v_ref)
    P = np.array([traj(t)[0][:2] for t in np.arange(0, 2 * math.pi * size / v_ref * 1.5, 0.2)])
    S = np.array([s[:2] for s in starts])
    allp = np.vstack([P, S])
    return allp.min(0) - MARGIN, allp.max(0) + MARGIN


def floor_points(name, size, step=0.15):
    """Points every ~step metres along one lap of the reference, from O (x along the arrow, y left)."""
    traj = make_trajectory(name, size, 0.15)
    period = 2 * math.pi * size / 0.15 if name == "circle" else 2 * math.pi / traj.W
    pts, last = [], None
    for t in np.arange(0, period, 0.05):
        p = traj(t)[0][:2]
        if last is None or np.hypot(*(p - last)) >= step:
            pts.append(p); last = p
    return np.array(pts)


def main(small=False):
    os.makedirs(OUT, exist_ok=True)
    layouts, margin = (LAYOUTS_SMALL, SMALL_MARGIN) if small else (LAYOUTS, MARGIN)
    suffix = "_small" if small else ""
    fig, axs = plt.subplots(1, 2, figsize=(12, 6.2))
    lines = ["Lab floor layout. O = reference start: tape a cross, and an arrow for the x axis (same for both layouts).",
             "Coordinates: x along the arrow, y to the LEFT of the arrow [m].",
             f"Clear box = all Gazebo robot/reference paths + {margin} m margin.", ""]
    for ax, (title, L) in zip(axs, layouts.items()):
        X, Y = [], []
        for run in L["runs"]:
            path = os.path.join(RES, run, "log.csv")
            if not os.path.exists(path):
                continue
            d = load(path)
            ax.plot(d["x"], d["y"], "r", lw=.6, alpha=.6)
            X += [*d["x"], *d["xd"]]; Y += [*d["y"], *d["yd"]]
        traj = make_trajectory(L["traj"], L["size"], 0.15)
        P = np.array([traj(t)[0] for t in np.arange(0, 90, 0.1)])
        dots = floor_points(L["traj"], L["size"])
        ax.plot(dots[:, 0], dots[:, 1], "o", mfc="none", mec="#1f77b4", ms=6)
        for i, (dx, dy) in enumerate(dots):
            ax.text(dx, dy, str(i + 1), fontsize=6, color="#1f77b4", ha="center", va="center")
        ax.plot(P[:, 0], P[:, 1], color="#1f77b4", lw=3, alpha=.45, label="reference path")
        X += [0.0]; Y += [0.0]
        x0, x1 = min(X) - margin, max(X) + margin
        y0, y1 = min(Y) - margin, max(Y) + margin
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, fill=False, ls="--", color="k"))
        ar = 0.45 * L["size"] if small else 0.45
        ax.annotate("", xy=(ar, 0), xytext=(0, 0), arrowprops=dict(arrowstyle="-|>", color="b", lw=2.5))
        ax.text(ar + 0.02, -0.02, "x", color="b", fontsize=11, va="top")
        ax.plot(0, 0, "bX", ms=13, label="O: reference start (tape cross + x arrow)")
        lines.append(f"{title}: clear box {x1 - x0:.2f} m × {y1 - y0:.2f} m, "
                     f"from O: {-x0:.2f} m behind, {x1:.2f} m ahead, {y1:.2f} m left, {-y0:.2f} m right")
        lines.append(f"    the reference leaves O at {math.degrees(P[0, 2]):.0f}° from the x arrow; "
                     "robot yaw below is measured from the x arrow, counter-clockwise")
        for k, (sx, sy, syaw) in L["starts"].items():
            al = 0.1 if small else 0.2
            ax.annotate("", xy=(sx + al * math.cos(syaw), sy + al * math.sin(syaw)), xytext=(sx, sy),
                        arrowprops=dict(arrowstyle="-|>", color="g", lw=1.8))
            ax.plot(sx, sy, "go", ms=6)
            ax.text(sx - 0.05, sy + 0.06, k, color="g", fontsize=11, fontweight="bold", ha="right")
            side = "left" if sy >= 0 else "right"
            lines.append(f"    start {k}: {abs(sx) * 100:.0f} cm {'ahead of' if sx >= 0 else 'behind'} O, "
                         f"{abs(sy) * 100:.0f} cm to the {side}, yaw {math.degrees(syaw):.0f}°  "
                         f"(start_x:={sx} start_y:={sy} start_yaw:={round(syaw, 4)})")
        far = max(np.hypot(np.array(X) - sx, np.array(Y) - sy).max() for sx, sy, _ in L["starts"].values())
        lines.append(f"    farthest the robot gets from any start: {far:.2f} m -> max_range "
                     f"{math.ceil(far * 10 + (1 if small else 3)) / 10:.1f}")
        if L["traj"] == "circle":
            lines.append(f"    draw the reference: circle, centre {L['size'] * 100:.0f} cm LEFT of O (straight left "
                         f"of the arrow), radius {L['size'] * 100:.0f} cm. It passes through O, tangent to the arrow.")
        lines.append("    or tape dots on the reference path (cm from O; x along the arrow, y to the left):")
        lines += [f"      {i + 1:2d}: x {dx * 100:6.1f}  y {dy * 100:6.1f}" for i, (dx, dy) in enumerate(dots)]
        lines.append("")
        ax.plot([], [], "r", lw=.8, label="robot paths (Gazebo)")
        ax.plot([], [], "go", label="robot start marks (arrow = heading)")
        ax.set_title(f"{title}: keep {x1 - x0:.1f} m × {y1 - y0:.1f} m clear", fontsize=10)
        ax.set_aspect("equal"); ax.grid(alpha=.3)
        ax.legend(fontsize=7, loc="upper center", bbox_to_anchor=(0.5, -0.12), ncol=2)
        ax.set_xlabel("x: along the taped arrow [m]"); ax.set_ylabel("y: left of the arrow [m]")
    fig.suptitle(("SMALL arena (4 × 5 ft): " if small else "Real-robot arena: ")
                 + "tape O, the start marks and the numbered path dots; keep the dashed box clear")
    fig.tight_layout(); fig.savefig(os.path.join(OUT, f"arena_plan{suffix}.png"), dpi=130); plt.close(fig)

    if not small:
        lines.append("Smaller room? Reference + starts only (no overshoot), margin included, size:=<s>:")
        for name, L in (("circle", LAYOUTS["circle, size 1 m"]), ("eight", LAYOUTS["figure-eight, size 1 m"])):
            for size in (1.0, 0.75, 0.5):
                lo, hi = ref_extent(name, size, L["starts"].values())
                lines.append(f"    {name:6s} size {size:4.2f}: {hi[0] - lo[0]:.2f} × {hi[1] - lo[1]:.2f} m")
    text = "\n".join(lines) + "\n"
    with open(os.path.join(OUT, f"arena_plan{suffix}.txt"), "w") as f:
        f.write(text)
    print(text + f"figure: {OUT}/arena_plan{suffix}.png")


if __name__ == "__main__":
    main(small=len(sys.argv) > 1 and sys.argv[1] == "small")
