"""Overlay several runs (e.g. FxT-ASMC vs. kinematic-only) for paper-style comparison figures.

    ros2 run fxt_asmc_controller compare_runs OUT_NAME RUN_A[:label] RUN_B[:label] ...
    e.g. compare_runs S2_compare S2_fxt:FxT-ASMC S2_kin:"kinematic only"

Runs are folder names under results/ (or paths). Figures and comparison.txt go to results/OUT_NAME/.
"""
import os
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

from fxt_asmc_controller.plot_results import drop_glitches, load  # noqa: E402

RESULTS = os.path.join(os.path.dirname(os.path.dirname(os.path.realpath(__file__))), 'results')
COLORS = ['b', 'r', 'g', 'm', 'k', 'c', 'tab:orange', 'tab:brown']
WIN_COLORS = {'v': 'tab:orange', 'ω': 'tab:green'}   # disturbance windows (d_v, d_ω)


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


def disturbance_windows(path, d):
    """Disturbance windows of a run, [(channel, t_on, t_off)]; empty without disturbance.

    The logged d cannot be used for this: it is the disturbance actually applied after the wheel
    limit, so in limited steps it is non-zero outside the windows."""
    if 'd_v' not in d or max(np.abs(d['d_v']).max(), np.abs(d['d_w']).max()) < 1e-6:
        return []
    try:
        with open(os.path.join(path, 'summary.txt')) as f:
            text = f.read()
    except OSError:
        text = ''
    m = re.search(r'disturbance windows: v ([\d.]+)-([\d.]+) s, w ([\d.]+)-([\d.]+) s', text)
    if m:
        a = [float(x) for x in m.groups()]
        return [('v', a[0], a[1]), ('ω', a[2], a[3])]
    m = re.search(r'ends at ([\d.]+) s', text)
    if m:   # one-lap runs before the windows were logged (until 2026-11-20): 35 % / 60 % of the lap to its end
        T = float(m.group(1))
        return [('v', 0.35 * T, T), ('ω', 0.6 * T, T)]
    # oldest runs (fixed switch-on times, open-ended reference): first non-zero logged value to the end
    return [(name, float(d['t'][np.argmax(np.abs(d[k]) > 1e-6)]), float(d['t'][-1]))
            for k, name in (('d_v', 'v'), ('d_w', 'ω')) if np.abs(d[k]).max() > 1e-6]


def response(d, t_on, t_off, tol=0.012):
    """How far a disturbance pushed the robot off the path, and when it was back.

    Returns (peak |e_pos| [mm], time of the peak [s], back-on-track time [s] or None): back on
    track = |e_pos| below tol from then on until the disturbance switches off."""
    m = (d['t'] >= t_on) & (d['t'] < t_off)
    if not m.any():
        return None
    t, pos = d['t'][m], np.hypot(d['ex'][m], d['ey'][m])
    k = int(np.argmax(pos))
    out = np.where(pos > tol)[0]
    if len(out) == 0:
        back = t_on
    elif out[-1] == len(t) - 1:
        back = None
    else:
        back = float(t[out[-1] + 1])
    return 1000 * pos[k], float(t[k]), back


def settle(t, bad):
    idx = np.where(bad)[0]
    if len(idx) == 0:
        return '0.0'
    return 'never' if idx[-1] == len(t) - 1 else f'{t[idx[-1] + 1]:.1f}'


def compare(out_name, run_args):
    paths, labels = zip(*map(resolve, run_args))
    runs = [(load(os.path.join(p, 'log.csv')), lab) for p, lab in zip(paths, labels)]
    out = os.path.join(RESULTS, out_name)
    os.makedirs(out, exist_ok=True)
    d0 = runs[0][0]
    t_end = min(d['t'][-1] for d, _ in runs)
    windows = []
    for p, (d, _) in zip(paths, runs):     # the first run with a disturbance gives the windows
        windows = disturbance_windows(p, d)
        if windows:
            break

    def draw_paths(ax, lw):
        ax.plot(d0['xd'], d0['yd'], color='#888', lw=3, alpha=.4, label='reference')
        for name, a, b in windows:      # the part of the reference driven while each channel acts
            m = (d0['t'] >= a) & (d0['t'] < b)
            ax.plot(d0['xd'][m], d0['yd'][m], color=WIN_COLORS[name], lw=9, alpha=.3,
                    solid_capstyle='butt', label=f'd_{name} on ({a:.1f}–{b:.1f} s)')
        for (d, lab), c in zip(runs, COLORS):
            ax.plot(d['x'], d['y'], c, lw=lw, label=lab)
        ax.set_aspect('equal'); ax.grid(alpha=.3)

    # one zoom per disturbance window, on the largest push of the first run (FxT-ASMC in R2/R3/S2/S3)
    zooms = [(r[0], r[1], name) for name, a, b in windows for r in [response(d0, a, b)] if r is not None]
    # main panel sized to the path's shape (the eight is twice as wide as tall); each zoom sits on the
    # side of the main panel nearest to the region it shows, stacked top to bottom by height
    xs = np.concatenate([d0['xd']] + [d['x'] for d, _ in runs])
    ys = np.concatenate([d0['yd']] + [d['y'] for d, _ in runs])
    aspect = min(max((np.ptp(xs) + .1) / (np.ptp(ys) + .1), .8), 2.5)
    zc = [(int(np.argmin(np.abs(d0['t'] - tk))), peak, name) for peak, tk, name in zooms]
    xmid = (xs.min() + xs.max()) / 2
    sides = {'left': sorted([z for z in zc if d0['x'][z[0]] < xmid], key=lambda z: -d0['y'][z[0]]),
             'right': sorted([z for z in zc if d0['x'][z[0]] >= xmid], key=lambda z: -d0['y'][z[0]])}
    rows = max(1, len(sides['left']), len(sides['right']))
    H = max(5.5, 3.3 * rows)
    cols = (['left'] if sides['left'] else []) + ['main'] + (['right'] if sides['right'] else [])
    widths = [H * aspect * .85 if c == 'main' else H / rows for c in cols]
    fig = plt.figure(figsize=(sum(widths) + 1.5, H + .8))
    gs = fig.add_gridspec(rows, len(cols), width_ratios=widths)
    ax = fig.add_subplot(gs[:, cols.index('main')])
    draw_paths(ax, 1.1)
    ax.legend(fontsize=8, loc='upper center', bbox_to_anchor=(.5, -.1), ncol=3, frameon=False)
    ax.set_xlabel('x [m]'); ax.set_ylabel('y [m]'); ax.set_title('Trajectories')
    for side in ('left', 'right'):
        for row, (k, peak, name) in enumerate(sides[side]):
            az = fig.add_subplot(gs[row, cols.index(side)])
            h = max(2.5 * peak / 1000, 0.05)
            draw_paths(az, 1.6)
            az.set_xlim(d0['x'][k] - h, d0['x'][k] + h); az.set_ylim(d0['y'][k] - h, d0['y'][k] + h)
            az.tick_params(labelsize=8)
            az.set_title(f'Zoom d_{name}: {runs[0][1]} {peak:.0f} mm off', fontsize=9, color=WIN_COLORS[name])
            ax.indicate_inset_zoom(az, edgecolor=WIN_COLORS[name])
    fig.tight_layout(); fig.savefig(os.path.join(out, 'trajectory.png'), dpi=130); plt.close(fig)

    panels = [('ex', 'e_x [m]'), ('ey', 'e_y [m]'), ('ephi', 'e_φ [rad]'),
              ('ev', 'e_v [m/s]'), ('ew', 'e_ω [rad/s]'), ('d_v', 'd_v [m/s]'), ('d_w', 'd_ω [rad/s]')]
    panels = [p for p in panels if p[0] in d0]
    fig, axs = plt.subplots(len(panels), 1, figsize=(7.5, 1.6 * len(panels) + .8), sharex=True)
    for ax, (key, lab) in zip(axs, panels):
        for (d, name), c in zip(runs, COLORS):
            ax.plot(d['t'], drop_glitches(d, key), c, lw=.9, label=name)
        for name, a, b in windows:
            ax.axvspan(a, b, color=WIN_COLORS[name], alpha=.15, lw=0,
                       label=f'd_{name} on' if ax is axs[0] else None)
        ax.set_ylabel(lab, fontsize=8); ax.grid(alpha=.3)
    axs[0].legend(fontsize=8, loc='upper right'); axs[0].set_title('Errors and applied disturbance (shaded: disturbance on)')
    axs[-1].set_xlabel('t [s]')
    fig.tight_layout(); fig.savefig(os.path.join(out, 'errors.png'), dpi=120); plt.close(fig)

    # statistics per time window, split at the disturbance switch-on and switch-off times
    edges = [0.0] + [x for _, a, b in windows for x in (a, b) if x < t_end]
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
    if windows:
        lines += ['', 'Disturbance response: largest distance from the path while the disturbance acts, and the time',
                  'from which the robot stays within 1.2 cm of the path until the disturbance switches off',
                  f"{'run':>36s}  {'channel, window [s]':>20s}  {'peak [mm] at [s]':>17s}  {'back on track [s]':>17s}"]
        for d, lab in runs:
            for name, a, b in windows:
                r = response(d, a, b)
                if r is None:
                    continue
                back = 'not before off' if r[2] is None else f'{r[2]:.1f} ({r[2] - a:.1f} after on)'
                lines.append(f'{lab[:36]:>36s}  {f"{name} {a:.1f}–{b:.1f}":>20s}  '
                             f'{f"{r[0]:.1f} at {r[1]:.1f}":>17s}  {back:>17s}')
    lines += ['', 'Convergence times (pos: |e_pos|<2 cm and |e_φ|<0.05 rad; vel: |e_v|<0.02 m/s and |e_ω|<0.05 rad/s;',
              'searched before the first disturbance)',
              f"{'run':>36s}  {'pos [s]':>8s}  {'vel [s]':>8s}  {'max |e_pos| [m]':>16s}"]
    t_cut = edges[1] if len(edges) > 2 else t_end
    for d, lab in runs:
        m = d['t'] < t_cut
        pos = np.hypot(d['ex'], d['ey'])
        tp = settle(d['t'][m], (pos[m] > 0.02) | (np.abs(d['ephi'][m]) > 0.05))
        tv = settle(d['t'][m], (np.abs(d['ev'][m]) > 0.02) | (np.abs(drop_glitches(d, 'ew')[m]) > 0.05))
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
