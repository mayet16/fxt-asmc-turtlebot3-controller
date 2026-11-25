"""Paper-style figures from a controller run log.

    ros2 run fxt_asmc_controller plot_results <run_dir_or_log.csv>
    python3 fxt_asmc_controller/plot_results.py results/<run>/log.csv
"""
import csv
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402


W_GLITCH = 2 * 2.84   # |ω| above twice the Burger's limit: odometry glitch


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in rows[0]}


def drop_glitches(d, key):
    """d[key] with odometry-glitch samples as NaN (gaps in plots). Logs written before the
    controller filtered them (until 2026-11-20) contain one ω ≈ -125 rad/s sample per lap."""
    if key in ('w', 'ew') and 'w' in d:
        return np.where(np.abs(d['w']) > W_GLITCH, np.nan, d[key])
    return d[key]


def settle_time(t, ex, ey, ephi, pos_tol=0.02, ang_tol=0.05):
    bad = np.where((np.hypot(ex, ey) > pos_tol) | (np.abs(ephi) > ang_tol))[0]
    if len(bad) == 0:
        return 0.0
    return None if bad[-1] == len(t) - 1 else float(t[bad[-1] + 1])


def plot(path):
    log_csv = os.path.join(path, 'log.csv') if os.path.isdir(path) else path
    out = os.path.dirname(os.path.abspath(log_csv))
    d = load(log_csv)
    t = d['t']

    fig, ax = plt.subplots(figsize=(6, 5.5))
    ax.plot(d['xd'], d['yd'], color='#1f77b4', lw=3, alpha=.4, label='reference')
    ax.plot(d['x'], d['y'], 'r', lw=1.2, label='robot')
    ax.plot(d['x'][0], d['y'][0], 'ko', ms=5, label='robot start')
    ax.plot(d['xd'][0], d['yd'][0], 'b^', ms=6, label='reference start')
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title('Trajectory (reference frame)')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'trajectory.png'), dpi=130); plt.close(fig)

    groups = [
        ('posture_errors.png', 'Posture errors', [('ex', 'e_x [m]'), ('ey', 'e_y [m]'), ('ephi', 'e_φ [rad]')]),
        ('velocity_errors.png', 'Velocity errors (v_c − v)', [('ev', 'e_v [m/s]'), ('ew', 'e_ω [rad/s]')]),
        ('commands.png', 'Velocities: command to /cmd_vel, desired v_c, measured',
         [(('u_v', 'vc', 'v'), 'v [m/s]'), (('u_w', 'wc', 'w'), 'ω [rad/s]')]),
        ('adaptive_gains.png', 'Sliding variables and adaptive gains',
         [('sigma_v', 'σ_1'), ('sigma_w', 'σ_2'), ('gamma_v', 'Γ̂_1'), ('gamma_w', 'Γ̂_2')]),
    ]
    if 'd_v' in d and (np.abs(d['d_v']).max() > 0 or np.abs(d['d_w']).max() > 0):
        groups.append(('disturbance.png', 'Applied disturbance (added to /cmd_vel)',
                       [('d_v', 'd_v [m/s]'), ('d_w', 'd_ω [rad/s]')]))
    for fname, title, panels in groups:
        fig, axs = plt.subplots(len(panels), 1, figsize=(7, 1.9 * len(panels) + .6), sharex=True)
        for ax, (key, lab) in zip(np.atleast_1d(axs), panels):
            if isinstance(key, tuple):
                for k, style, name in zip(key, ('b-', 'g--', 'r-'), ('/cmd_vel', 'v_c (desired)', 'measured')):
                    ax.plot(t, drop_glitches(d, k), style, lw=.9, label=name)
                ax.legend(fontsize=7, loc='upper right')
            else:
                ax.plot(t, drop_glitches(d, key), 'b', lw=.9)
            ax.set_ylabel(lab); ax.grid(alpha=.3)
        np.atleast_1d(axs)[0].set_title(title); np.atleast_1d(axs)[-1].set_xlabel('t [s]')
        fig.tight_layout(); fig.savefig(os.path.join(out, fname), dpi=120); plt.close(fig)

    ts = settle_time(t, d['ex'], d['ey'], d['ephi'])
    tail = t > t[-1] / 2
    pos = np.hypot(d['ex'], d['ey'])
    summary = (f"converged (|e_pos|<2 cm, |e_φ|<0.05 rad): "
               f"{'not within run' if ts is None else f'{ts:.1f} s'}\n"
               f"RMS position error, 2nd half: {1000 * np.sqrt(np.mean(pos[tail] ** 2)):.1f} mm\n"
               f"RMS heading error, 2nd half:  {np.sqrt(np.mean(d['ephi'][tail] ** 2)):.4f} rad\n")
    with open(os.path.join(out, 'summary.txt'), 'w') as f:
        f.write(summary)
    return out, summary


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        sys.exit(1)
    out, summary = plot(sys.argv[1])
    print(summary + f'figures in {out}')


if __name__ == '__main__':
    main()
