"""Overlay several runs (e.g. FxT-ASMC vs. kinematic-only) for paper-style comparison figures.

    ros2 run fxt_asmc_controller compare_runs OUT_NAME RUN_A[:label] RUN_B[:label] ...
    e.g. compare_runs S2_compare S2_fxt:FxT-ASMC S2_kin:"kinematic only"

Runs are folder names under results/ (or paths). Figures and comparison.txt go to results/OUT_NAME/.
"""
import os
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from fxt_asmc_controller.plot_results import load  # noqa: E402

RESULTS = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'results')
COLORS = ['b', 'r', 'g', 'm', 'k', 'c', 'tab:orange', 'tab:brown']


def resolve(arg):
    name, _, label = arg.partition(':')
    path = name if os.path.isdir(name) else os.path.join(RESULTS, name)
    return path, (label or os.path.basename(path.rstrip('/')))


def window_stats(d, t0, t1):
    m = (d['t'] >= t0) & (d['t'] < t1)
    if not m.any():
        return None
    pos = np.hypot(d['ex'][m], d['ey'][m])
    return 1000 * np.sqrt(np.mean(pos ** 2)), 1000 * pos.max(), np.sqrt(np.mean(d['ephi'][m] ** 2))


def settle(t, bad):
    idx = np.where(bad)[0]
    if len(idx) == 0:
        return '0.0'
    return 'never' if idx[-1] == len(t) - 1 else f'{t[idx[-1] + 1]:.1f}'


def compare(out_name, run_args):
    runs = [(load(os.path.join(p, 'log.csv')), lab) for p, lab in map(resolve, run_args)]
    out = os.path.join(RESULTS, out_name)
    os.makedirs(out, exist_ok=True)

    fig, ax = plt.subplots(figsize=(6, 5.5))
    d0 = runs[0][0]
    ax.plot(d0['xd'], d0['yd'], color='#888', lw=3, alpha=.4, label='reference')
    for (d, lab), c in zip(runs, COLORS):
        ax.plot(d['x'], d['y'], c, lw=1.1, label=lab)
    ax.set_aspect('equal'); ax.grid(alpha=.3); ax.legend(fontsize=8)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title('Trajectories')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'trajectory.png'), dpi=130); plt.close(fig)

    panels = [('ex', 'e_x [m]'), ('ey', 'e_y [m]'), ('ephi', 'e_φ [rad]'),
              ('ev', 'e_v [m/s]'), ('ew', 'e_ω [rad/s]'), ('d_v', 'd_v [m/s]'), ('d_w', 'd_ω [rad/s]')]
    panels = [p for p in panels if p[0] in d0]
    fig, axs = plt.subplots(len(panels), 1, figsize=(7.5, 1.6 * len(panels) + .8), sharex=True)
    for ax, (key, lab) in zip(axs, panels):
        for (d, name), c in zip(runs, COLORS):
            ax.plot(d['t'], d[key], c, lw=.9, label=name)
        ax.set_ylabel(lab, fontsize=8); ax.grid(alpha=.3)
    axs[0].legend(fontsize=8, loc='upper right'); axs[0].set_title('Errors and applied disturbance')
    axs[-1].set_xlabel('t [s]')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'errors.png'), dpi=120); plt.close(fig)

    # statistics per time window, split at the disturbance switch-on times
    t_end = min(d['t'][-1] for d, _ in runs)
    edges = [0.0]
    for key in ('d_v', 'd_w'):
        if key in d0 and np.abs(d0[key]).max() > 1e-6:
            edges.append(float(d0['t'][np.argmax(np.abs(d0[key]) > 1e-6)]))
    edges = sorted(set(edges)) + [t_end]
    lines = [f"{'window':>14s}  " + '  '.join(f'{lab[:22]:>34s}' for _, lab in runs),
             f"{'':>14s}  " + '  '.join(f"{'RMS pos | max pos [mm] | RMS φ [rad]':>34s}" for _ in runs)]
    for a, b in zip(edges[:-1], edges[1:]):
        a2 = a + 2.0 if a > 0 else min(6.0, b)   # skip the 2 s transient after a switch, and the initial convergence
        if b - a2 < 0.5:                          # nothing left of this window (short lap)
            continue
        cells = []
        for d, _ in runs:
            s = window_stats(d, a2, b)
            cells.append('n/a' if s is None else f'{s[0]:8.1f} | {s[1]:8.1f} | {s[2]:.4f}')
        lines.append(f'{a2:5.1f}–{b:5.1f} s    ' + '  '.join(f'{c:>34s}' for c in cells))
    lines += ['', 'Convergence times (pos: |e_pos|<2 cm and |e_φ|<0.05 rad; vel: |e_v|<0.02 m/s and |e_ω|<0.05 rad/s;',
              'searched before the first disturbance)',
              f"{'run':>36s}  {'pos [s]':>8s}  {'vel [s]':>8s}  {'max |e_pos| [m]':>16s}"]
    t_cut = edges[1] if len(edges) > 2 else t_end
    for d, lab in runs:
        m = d['t'] < t_cut
        pos = np.hypot(d['ex'], d['ey'])
        tp = settle(d['t'][m], (pos[m] > 0.02) | (np.abs(d['ephi'][m]) > 0.05))
        tv = settle(d['t'][m], (np.abs(d['ev'][m]) > 0.02) | (np.abs(d['ew'][m]) > 0.05))
        lines.append(f'{lab[:36]:>36s}  {tp:>8s}  {tv:>8s}  {pos.max():16.3f}')
    text = '\n'.join(lines) + '\n'
    with open(os.path.join(out, 'comparison.txt'), 'w') as f:
        f.write(text)
    return out, text


def main():
    if len(sys.argv) < 4:
        print(__doc__)
        sys.exit(1)
    out, text = compare(sys.argv[1], sys.argv[2:])
    print(text + f'figures in {out}')


if __name__ == '__main__':
    main()
