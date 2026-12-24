#!/usr/bin/env python3
"""Compare Pure Pursuit (L=1.0) vs Waypoint Follower on a rounded square (corner_r=1.2)."""

import os
import signal
import subprocess
import time

from analyze_pure_pursuit import analyze_run, fmt_t
import matplotlib.pyplot as plt
from turtle_ctrl.path_utils import make_rounded_square

OUT_DIR = 'results/p2/rounded_square'
CORNER_R = 1.2
N_ARC = 9  # 10 degrees per corner waypoint
LAPS = 2


def flatten(pts: list[tuple[float, float]]) -> str:
    flat = [round(coord, 4) for p in pts for coord in p]
    return '[' + ', '.join(f'{c:.4f}' for c in flat) + ']'


def teleport(x: float, y: float, theta: float):
    subprocess.run(
        [
            'ros2', 'service', 'call', '/turtle1/teleport_absolute',
            'turtlesim/srv/TeleportAbsolute',
            f'{{x: {x}, y: {y}, theta: {theta}}}',
        ],
        check=True,
        stdout=subprocess.DEVNULL,
    )
    subprocess.run(
        ['ros2', 'service', 'call', '/clear', 'std_srvs/srv/Empty', '{}'],
        check=True,
        stdout=subprocess.DEVNULL,
    )


def stop_proc(proc: subprocess.Popen):
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def run_trial(label: str, cmd: list[str], start_x: float, start_y: float) -> str:
    out_csv = os.path.join(OUT_DIR, f'{label}.csv')
    print(f'\n=== Running {label} -> {out_csv} ===')
    teleport(start_x, start_y, 0.0)
    time.sleep(0.3)

    logger = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'trial_logger', '--ros-args',
            '-p', f'output_path:={out_csv}',
        ],
        start_new_session=True,
    )
    ctrl = subprocess.Popen(cmd, start_new_session=True)
    try:
        ctrl.wait(timeout=60)
    except subprocess.TimeoutExpired:
        print(f'  -> {label} timed out (DNF)')
    finally:
        if ctrl.poll() is None:
            stop_proc(ctrl)
        stop_proc(logger)
    time.sleep(1.2)
    return out_csv


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    one_lap = make_rounded_square(2.0, 2.0, 8.0, 8.0, corner_r=CORNER_R, n_arc=N_ARC, laps=1)
    two_laps = make_rounded_square(2.0, 2.0, 8.0, 8.0, corner_r=CORNER_R, n_arc=N_ARC, laps=LAPS)
    start_x, start_y = one_lap[0]

    pp_csv = run_trial(
        'pp_L1.0',
        [
            'ros2', 'run', 'turtle_ctrl', 'pure_pursuit_node', '--ros-args',
            '-r', '/turtle1/cmd_vel:=/cmd_vel_raw',
            '-p', 'path_type:=custom',
            '-p', f'path:={flatten(two_laps)}',
            '-p', 'lookahead:=1.0',
            '-p', 'v_cmd:=2.0',
            '-p', 'w_max:=4.0',
            '-p', 'tolerance:=0.1',
        ],
        start_x,
        start_y,
    )
    wp_csv = run_trial(
        'wp_r0.5',
        [
            'ros2', 'run', 'turtle_ctrl', 'waypoint_follower', '--ros-args',
            '-r', '/turtle1/cmd_vel:=/cmd_vel_raw',
            '-p', f'waypoints:={flatten(one_lap[1:])}',
            '-p', 'switch_radius:=0.5',
            '-p', 'tolerance:=0.1',
            '-p', f'laps:={LAPS}',
        ],
        start_x,
        start_y,
    )

    m_pp = analyze_run(pp_csv, one_lap, laps=LAPS)
    m_wp = analyze_run(wp_csv, one_lap, laps=LAPS)

    print('\n### Rounded Square (corner_r=1.2 m, 2 laps)')
    print('| Controller | 2-Lap Time (s) | Avg Lap Time (s) | Mean CTE (m) | Max CTE (m) |')
    print('|---|---:|---:|---:|---:|')
    for name, m in (('Pure Pursuit (L=1.0)', m_pp), ('Waypoint Follower (r=0.5)', m_wp)):
        print(
            f"| {name} | {fmt_t(m['total_time'])} | {fmt_t(m['lap_time'])} | "
            f"{m['mean_cte']:.3f} | {m['max_cte']:.3f} |"
        )

    fig, ax = plt.subplots(figsize=(6, 6))
    ax.plot([p[0] for p in one_lap], [p[1] for p in one_lap], 'k--', label='ideal rounded square')
    ax.plot(m_pp['xs'], m_pp['ys'], label='Pure Pursuit (L=1.0)', alpha=0.9)
    ax.plot(m_wp['xs'], m_wp['ys'], label='Waypoint Follower (r=0.5)', alpha=0.9)
    ax.set_title('Rounded Square (r=1.2m): Pure Pursuit vs Waypoint Follower')
    ax.set_xlim(1.0, 9.0)
    ax.set_ylim(1.0, 9.0)
    ax.set_aspect('equal')
    ax.grid(True, alpha=0.4)
    ax.legend()

    out_png = os.path.join(OUT_DIR, 'rounded_square_comparison.png')
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    print(f'\nSaved plot to {out_png}')


if __name__ == '__main__':
    main()
