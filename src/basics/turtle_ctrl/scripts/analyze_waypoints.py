#!/usr/bin/env python3
"""Analyze and plot 2-lap square waypoint trials across switch radii."""

import glob
import os
import sys

from analyze_trials import load_trial

import matplotlib.pyplot as plt

from turtle_ctrl.path_utils import cross_track_error

SQUARE_POLY = [(2.0, 2.0), (8.0, 2.0), (8.0, 8.0), (2.0, 8.0), (2.0, 2.0)]


def analyze_file(path: str):
    rows = load_trial(path)
    start_idx = next(
        (i for i, r in enumerate(rows) if abs(r['v']) > 0.05 or abs(r['w']) > 0.05),
        0,
    )
    end_idx = max(
        (i for i, r in enumerate(rows) if abs(r['v']) > 0.05 or abs(r['w']) > 0.05),
        default=len(rows) - 1,
    )
    rows = rows[start_idx:end_idx + 1]
    t0 = rows[0]['t']
    times = [r['t'] - t0 for r in rows]
    xs = [r['x'] for r in rows]
    ys = [r['y'] for r in rows]
    vs = [r['v'] for r in rows]
    ctes = [cross_track_error((x, y), SQUARE_POLY) for x, y in zip(xs, ys)]

    return {
        'total_time': times[-1],
        'lap_time': times[-1] / 2.0,
        'mean_cte': sum(ctes) / len(ctes),
        'max_cte': max(ctes),
        'times': times,
        'xs': xs,
        'ys': ys,
        'vs': vs,
    }


def main():
    trial_dir = sys.argv[1] if len(sys.argv) > 1 else 'results/p2/waypoints'
    csv_files = sorted(glob.glob(os.path.join(trial_dir, '*.csv')))
    if not csv_files:
        print(f'No CSV files found in {trial_dir}')
        sys.exit(1)

    print('| Trial | 2-Lap Time (s) | Avg Lap Time (s) | Mean CTE (m) | Max CTE (m) |')
    print('|---|---:|---:|---:|---:|')

    fig, (ax_xy, ax_v) = plt.subplots(1, 2, figsize=(12, 5))
    sq_x = [p[0] for p in SQUARE_POLY]
    sq_y = [p[1] for p in SQUARE_POLY]
    ax_xy.plot(sq_x, sq_y, 'k--', linewidth=1.5, label='ideal square')

    for path in csv_files:
        name = os.path.splitext(os.path.basename(path))[0]
        m = analyze_file(path)
        print(
            f"| {name} | {m['total_time']:.2f} | {m['lap_time']:.2f} | "
            f"{m['mean_cte']:.3f} | {m['max_cte']:.3f} |"
        )
        ax_xy.plot(m['xs'], m['ys'], label=name, alpha=0.85)
        ax_v.plot(m['times'], m['vs'], label=name, alpha=0.85)

    ax_xy.set_title('2-Lap Square Trajectories by Switch Radius')
    ax_xy.set_xlabel('x')
    ax_xy.set_ylabel('y')
    ax_xy.set_xlim(0.5, 9.5)
    ax_xy.set_ylim(0.5, 9.5)
    ax_xy.set_aspect('equal')
    ax_xy.grid(True, alpha=0.4)
    ax_xy.legend()

    ax_v.set_title('Linear Velocity v(t) by Switch Radius')
    ax_v.set_xlabel('t (s)')
    ax_v.set_ylabel('v (m/s)')
    ax_v.grid(True, alpha=0.4)
    ax_v.legend()

    out_png = os.path.join(trial_dir, 'waypoints_comparison.png')
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    print(f'\nSaved plot to {out_png}')


if __name__ == '__main__':
    main()
