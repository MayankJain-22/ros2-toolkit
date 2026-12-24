#!/usr/bin/env python3
"""Analyze Pure Pursuit L-sweep and compare against Stage 5 Waypoint Follower."""

import math
import os
import sys

from analyze_trials import load_trial
import matplotlib.pyplot as plt
from turtle_ctrl.path_utils import cross_track_error, make_circle


PP_DIR = 'results/p2/pure_pursuit'
WP_DIR = 'results/p2/waypoints'
LOOKAHEADS = [0.3, 0.6, 1.0, 1.5]
SQUARE_POLY = [(2.0, 2.0), (8.0, 2.0), (8.0, 8.0), (2.0, 8.0), (2.0, 2.0)]
CIRCLE_POLY = make_circle(5.5, 5.5, 3.0, n=120, laps=1)
TOL = 0.1


def analyze_run(path: str, ref_poly: list, laps: int):
    rows = load_trial(path)
    start_idx = next(
        (i for i, r in enumerate(rows) if abs(r['v']) > 0.05 or abs(r['w']) > 0.05),
        0,
    )
    rows = rows[start_idx:]

    # End time at node finish: first entry into final goal tolerance in the last 25% of samples
    gx, gy = ref_poly[-1]
    tail_start = int(0.75 * len(rows))
    end_idx = next(
        (
            i for i in range(tail_start, len(rows))
            if math.hypot(rows[i]['x'] - gx, rows[i]['y'] - gy) <= TOL
        ),
        None,
    )

    finished = end_idx is not None
    if finished:
        rows = rows[:end_idx + 1]

    t0 = rows[0]['t']
    total_time = (rows[-1]['t'] - t0) if finished else float('nan')
    xs = [r['x'] for r in rows]
    ys = [r['y'] for r in rows]
    ctes = [cross_track_error((x, y), ref_poly) for x, y in zip(xs, ys)]

    return {
        'finished': finished,
        'total_time': total_time,
        'lap_time': total_time / laps if finished else float('nan'),
        'mean_cte': sum(ctes) / len(ctes),
        'max_cte': max(ctes),
        'xs': xs,
        'ys': ys,
    }


def fmt_t(val: float) -> str:
    return 'DNF' if math.isnan(val) else f'{val:.2f}'


def main():
    pp_dir = sys.argv[1] if len(sys.argv) > 1 else PP_DIR
    wp_dir = sys.argv[2] if len(sys.argv) > 2 else WP_DIR

    sq_results = {}
    ci_results = {}

    print('### 1. Pure Pursuit — 2-Lap Square L-Sweep')
    print('| Look-ahead L (m) | 2-Lap Time (s) | Avg Lap Time (s) | Mean CTE (m) | Max CTE (m) |')
    print('|---:|---:|---:|---:|---:|')
    for L in LOOKAHEADS:
        csv_path = os.path.join(pp_dir, f'square_L{L:.1f}.csv')
        m = analyze_run(csv_path, SQUARE_POLY, laps=2)
        sq_results[L] = m
        print(
            f"| {L:.1f} | {fmt_t(m['total_time'])} | {fmt_t(m['lap_time'])} | "
            f"{m['mean_cte']:.3f} | {m['max_cte']:.3f} |"
        )

    print('\n### 2. Pure Pursuit — Circle (r=3) L-Sweep')
    print('| Look-ahead L (m) | Lap Time (s) | Mean CTE (m) | Max CTE (m) |')
    print('|---:|---:|---:|---:|')
    for L in LOOKAHEADS:
        csv_path = os.path.join(pp_dir, f'circle_L{L:.1f}.csv')
        m = analyze_run(csv_path, CIRCLE_POLY, laps=1)
        ci_results[L] = m
        print(
            f"| {L:.1f} | {fmt_t(m['lap_time'])} | "
            f"{m['mean_cte']:.3f} | {m['max_cte']:.3f} |"
        )

    finished_Ls = [L for L, m in sq_results.items() if m['finished']]
    best_L = min(finished_Ls, key=lambda k: sq_results[k]['mean_cte']) if finished_Ls else 1.0

    print(
        f'\n### 3. Comparison on 2-Lap Square '
        f'(Best PP L={best_L:.1f} vs. Stage 5 Waypoint Follower)'
    )
    print('| Controller | 2-Lap Time (s) | Avg Lap Time (s) | Mean CTE (m) | Max CTE (m) |')
    print('|---|---:|---:|---:|---:|')
    bp = sq_results[best_L]
    print(
        f"| Pure Pursuit (L={best_L:.1f}) | {fmt_t(bp['total_time'])} | "
        f"{fmt_t(bp['lap_time'])} | {bp['mean_cte']:.3f} | {bp['max_cte']:.3f} |"
    )
    for label, fname in (
        ('Waypoint Follower (r=0.5)', 'wp_r0.5.csv'),
        ('Waypoint Follower (r=1.0)', 'wp_r1.0.csv'),
    ):
        wp_path = os.path.join(wp_dir, fname)
        if os.path.exists(wp_path):
            wm = analyze_run(wp_path, SQUARE_POLY, laps=2)
            print(
                f"| {label} | {fmt_t(wm['total_time'])} | {fmt_t(wm['lap_time'])} | "
                f"{wm['mean_cte']:.3f} | {wm['max_cte']:.3f} |"
            )

    # Plot 1: 2x4 grid — Row 0 = Square for each L, Row 1 = Circle for each L
    n_cols = len(LOOKAHEADS)
    fig, axes = plt.subplots(2, n_cols, figsize=(3.6 * n_cols, 7.2))
    sq_x = [p[0] for p in SQUARE_POLY]
    sq_y = [p[1] for p in SQUARE_POLY]
    ci_x = [p[0] for p in CIRCLE_POLY]
    ci_y = [p[1] for p in CIRCLE_POLY]

    for col, L in enumerate(LOOKAHEADS):
        # Row 0: Square
        ax_sq = axes[0][col]
        m_sq = sq_results[L]
        sq_tag = '' if m_sq['finished'] else ' (DNF)'
        ax_sq.plot(sq_x, sq_y, 'k--', linewidth=1.2, label='ideal')
        ax_sq.plot(m_sq['xs'], m_sq['ys'], color='tab:blue', linewidth=1.3, label='actual')
        ax_sq.set_title(
            f'Square L={L:.1f}{sq_tag}\n'
            f"CTE mean={m_sq['mean_cte']:.2f}, max={m_sq['max_cte']:.2f}",
            fontsize=9,
        )
        ax_sq.set_xlim(0.0, 11.0)
        ax_sq.set_ylim(0.0, 11.0)
        ax_sq.set_aspect('equal')
        ax_sq.grid(True, alpha=0.4)
        if col == 0:
            ax_sq.set_ylabel('y (m)')
            ax_sq.legend(fontsize=8)

        # Row 1: Circle
        ax_ci = axes[1][col]
        m_ci = ci_results[L]
        ci_tag = '' if m_ci['finished'] else ' (DNF)'
        ax_ci.plot(ci_x, ci_y, 'k--', linewidth=1.2, label='ideal')
        ax_ci.plot(m_ci['xs'], m_ci['ys'], color='tab:orange', linewidth=1.3, label='actual')
        ax_ci.set_title(
            f'Circle L={L:.1f}{ci_tag}\n'
            f"CTE mean={m_ci['mean_cte']:.2f}, max={m_ci['max_cte']:.2f}",
            fontsize=9,
        )
        ax_ci.set_xlim(0.0, 11.0)
        ax_ci.set_ylim(0.0, 11.0)
        ax_ci.set_aspect('equal')
        ax_ci.set_xlabel('x (m)')
        ax_ci.grid(True, alpha=0.4)
        if col == 0:
            ax_ci.set_ylabel('y (m)')
            ax_ci.legend(fontsize=8)

    fig.suptitle('Pure Pursuit Trajectories by Look-ahead Distance L', fontsize=12)
    fig.tight_layout()
    traj_out = os.path.join(pp_dir, 'pure_pursuit_trajectories.png')
    fig.savefig(traj_out, dpi=150)

    # Plot 2: CTE vs L
    fig2, (ax_m, ax_x) = plt.subplots(1, 2, figsize=(11, 4.5))
    ax_m.plot(LOOKAHEADS, [sq_results[L]['mean_cte'] for L in LOOKAHEADS], 'o-', label='Square')
    ax_m.plot(LOOKAHEADS, [ci_results[L]['mean_cte'] for L in LOOKAHEADS], 's-', label='Circle')
    ax_m.set_title('Mean CTE vs Look-ahead Distance L')
    ax_m.set_xlabel('L (m)')
    ax_m.set_ylabel('Mean CTE (m)')
    ax_m.grid(True, alpha=0.4)
    ax_m.legend()

    ax_x.plot(LOOKAHEADS, [sq_results[L]['max_cte'] for L in LOOKAHEADS], 'o-', label='Square')
    ax_x.plot(LOOKAHEADS, [ci_results[L]['max_cte'] for L in LOOKAHEADS], 's-', label='Circle')
    ax_x.set_title('Max CTE vs Look-ahead Distance L')
    ax_x.set_xlabel('L (m)')
    ax_x.set_ylabel('Max CTE (m)')
    ax_x.grid(True, alpha=0.4)
    ax_x.legend()

    cte_out = os.path.join(pp_dir, 'cte_vs_L.png')
    fig2.tight_layout()
    fig2.savefig(cte_out, dpi=150)
    print(f'\nSaved plots to {traj_out} and {cte_out}')


if __name__ == '__main__':
    main()
