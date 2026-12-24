#!/usr/bin/env python3
"""Compute position and heading metrics and per-pose comparison plots."""

import csv
import glob
import math
import os
import statistics
import sys

import matplotlib.pyplot as plt

POS_TOL = 0.2       # Wider than controller latch (0.1) to measure true settling
HEADING_TOL = 0.1   # rad (~5.7 deg)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def load_trial(path: str):
    rows = []
    with open(path, newline='') as f:
        for row in csv.DictReader(f):
            rows.append({k: float(v) for k, v in row.items()})
    return rows


def compute_metrics(rows):
    if len(rows) < 2:
        return None

    # Start clock when the robot actually begins moving (exclude ros2 startup delay)
    start_idx = next(
        (i for i, r in enumerate(rows) if abs(r['v']) > 0.05 or abs(r['w']) > 0.05),
        0,
    )
    rows = rows[start_idx:]
    if len(rows) < 2:
        return None

    t0 = rows[0]['t']
    sx, sy = rows[0]['x'], rows[0]['y']
    gx, gy = rows[0]['goal_x'], rows[0]['goal_y']

    path_dx, path_dy = gx - sx, gy - sy
    path_len = math.hypot(path_dx, path_dy)
    ux = path_dx / path_len if path_len > 1e-9 else 1.0
    uy = path_dy / path_len if path_len > 1e-9 else 0.0

    times, dist_errs, head_errs, path_devs = [], [], [], []
    max_proj = 0.0

    for r in rows:
        t = r['t'] - t0
        px, py = r['x'] - sx, r['y'] - sy
        dist_err = math.hypot(gx - r['x'], gy - r['y'])
        desired_theta = math.atan2(gy - r['y'], gx - r['x'])
        h_err = wrap_angle(desired_theta - r['theta'])
        proj = px * ux + py * uy
        dev = abs(px * uy - py * ux)

        times.append(t)
        dist_errs.append(dist_err)
        head_errs.append(h_err)
        path_devs.append(dev)
        if proj > max_proj:
            max_proj = proj

    # Position settling time (last sample outside POS_TOL)
    outside_pos = [i for i, e in enumerate(dist_errs) if e > POS_TOL]
    if not outside_pos:
        pos_settling = 0.0
    elif outside_pos[-1] == len(dist_errs) - 1:
        pos_settling = float('nan')
    else:
        pos_settling = times[outside_pos[-1] + 1]

    # Active approach window for heading metrics (before near-goal atan2 flip)
    arrive_idx = next(
        (i for i, e in enumerate(dist_errs) if e <= POS_TOL),
        len(dist_errs),
    )
    act_times = times[:arrive_idx]
    act_herrs = head_errs[:arrive_idx]
    has_turn = bool(act_herrs) and abs(act_herrs[0]) >= 0.05

    if not has_turn:
        turn_settling = 0.0
        head_overshoot = 0.0
    else:
        h0 = act_herrs[0]
        outside_h = [i for i, e in enumerate(act_herrs) if abs(e) > HEADING_TOL]
        if not outside_h:
            turn_settling = 0.0
        elif outside_h[-1] == len(act_herrs) - 1:
            turn_settling = float('nan')
        else:
            turn_settling = act_times[outside_h[-1] + 1]

        # Peak heading error with the opposite sign to initial heading error
        if h0 > 0.0:
            head_overshoot = max(0.0, -min(act_herrs))
        else:
            head_overshoot = max(0.0, max(act_herrs))

    return {
        'has_turn': has_turn,
        'pos_settling': pos_settling,
        'turn_settling': turn_settling,
        'head_overshoot': head_overshoot,
        'pos_overshoot': max(0.0, max_proj - path_len),
        'mean_dev': sum(path_devs) / len(path_devs),
        'max_dev': max(path_devs),
        'times': times,
        'act_times': act_times,
        'act_herrs': act_herrs,
        'xs': [r['x'] for r in rows],
        'ys': [r['y'] for r in rows],
        'goal': (gx, gy),
    }


def fmt(val: float, digits: int = 2) -> str:
    return 'DNF' if math.isnan(val) else f'{val:.{digits}f}'


def summary_row(label: str, items: list, fn) -> str:
    def agg(key, turn_only=False):
        subset = [m for m in items if (not turn_only or m['has_turn'])]
        dnfs = sum(1 for m in subset if math.isnan(m[key]))
        vals = [m[key] for m in subset if not math.isnan(m[key])]
        if not vals:
            return f'DNF ({dnfs})'
        digits = 2 if key in ('pos_settling', 'turn_settling') else 3
        val_str = f'{fn(vals):.{digits}f}'
        return f'{val_str} ({dnfs} DNF)' if dnfs else val_str

    return (
        f"| **{label}** | {agg('pos_settling')} | {agg('turn_settling', turn_only=True)} | "
        f"{agg('head_overshoot', turn_only=True)} | {agg('mean_dev')} | {agg('max_dev')} |"
    )


def main():
    trial_dir = sys.argv[1] if len(sys.argv) > 1 else 'results/p2/trials'
    csv_files = sorted(glob.glob(os.path.join(trial_dir, '*.csv')))
    if not csv_files:
        print(f'No CSV files found in {trial_dir}')
        sys.exit(1)

    by_config = {}
    by_pose = {}

    print(
        '| Trial | Pos Settle (s) | Turn Settle (s) | Head Overshoot (rad) '
        '| Mean Path Dev (m) | Max Path Dev (m) |'
    )
    print('|---|---:|---:|---:|---:|---:|')

    for path in csv_files:
        name = os.path.splitext(os.path.basename(path))[0]
        m = compute_metrics(load_trial(path))
        if m is None:
            continue

        print(
            f"| {name} | {fmt(m['pos_settling'])} | {fmt(m['turn_settling'])} | "
            f"{fmt(m['head_overshoot'], 3)} | {fmt(m['mean_dev'], 3)} | {fmt(m['max_dev'], 3)} |"
        )

        if '_trial_' in name:
            cfg, pose_id = name.split('_trial_', 1)
            by_config.setdefault(cfg, []).append(m)
            by_pose.setdefault(pose_id, {})[cfg] = m

    for cfg, items in by_config.items():
        print(summary_row(f'{cfg} MEAN', items, statistics.mean))
        print(summary_row(f'{cfg} MEDIAN', items, statistics.median))

    poses = sorted(by_pose.keys())
    if poses:
        n = len(poses)
        cols = min(5, n)
        rows_n = math.ceil(n / cols)

        fig_xy, axes_xy = plt.subplots(
            rows_n, cols, figsize=(3.2 * cols, 3.2 * rows_n), squeeze=False
            )
        fig_h, axes_h = plt.subplots(
            rows_n, cols, figsize=(3.2 * cols, 2.8 * rows_n), squeeze=False
            )

        for idx, pose_id in enumerate(poses):
            r, c = divmod(idx, cols)
            ax_xy = axes_xy[r][c]
            ax_h = axes_h[r][c]

            for cfg, m in sorted(by_pose[pose_id].items()):
                style = '--' if cfg == 'p_only' else '-'
                ax_xy.plot(m['xs'], m['ys'], linestyle=style, label=cfg)
                ax_h.plot(m['act_times'], m['act_herrs'], linestyle=style, label=cfg)

            gx, gy = next(iter(by_pose[pose_id].values()))['goal']
            ax_xy.plot(gx, gy, 'r*', markersize=8)
            ax_xy.set_title(f'Pose {pose_id}')
            ax_xy.set_xlim(0, 11)
            ax_xy.set_ylim(0, 11)
            ax_xy.set_aspect('equal')
            ax_xy.grid(True, alpha=0.4)

            ax_h.axhline(HEADING_TOL, color='gray', linestyle=':', linewidth=0.8)
            ax_h.axhline(-HEADING_TOL, color='gray', linestyle=':', linewidth=0.8)
            ax_h.set_title(f'Pose {pose_id} heading err')
            ax_h.set_xlabel('t (s)')
            ax_h.set_ylabel('rad')
            ax_h.grid(True, alpha=0.4)

            if idx == 0:
                ax_xy.legend(fontsize=8)
                ax_h.legend(fontsize=8)

        fig_xy.suptitle('XY Trajectories by Pose (dashed = p_only, solid = tuned)')
        fig_xy.tight_layout()
        xy_out = os.path.join(trial_dir, 'trajectories_grid.png')
        fig_xy.savefig(xy_out, dpi=150)

        fig_h.suptitle('Heading Error vs Time by Pose (dashed = p_only, solid = tuned)')
        fig_h.tight_layout()
        h_out = os.path.join(trial_dir, 'heading_error_grid.png')
        fig_h.savefig(h_out, dpi=150)
        print(f'\nSaved plots to {xy_out} and {h_out}')


if __name__ == '__main__':
    main()
