#!/usr/bin/env python3
"""Sweep kp_ang and kd_ang on Pose 04 and Pose 09 and plot heading error."""

import math
import os
import signal
import subprocess
import sys
import time

from analyze_trials import compute_metrics, load_trial

import matplotlib.pyplot as plt


GOAL_X, GOAL_Y = 8.0, 8.0
SWEEP_DIR = 'results/p2/sweep'
DURATION_SEC = 10.0

SWEEP_POSES = {
    'pose04': (2.0, 5.0, 0.0),
    'pose09': (4.0, 4.0, -2.336),  # 0.02 rad off exact pi to avoid coin-flip dither
}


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


def run_case(label: str, pose_name: str, pose, kp: float, ki: float, kd: float) -> str:
    x, y, theta = pose
    out_csv = os.path.join(SWEEP_DIR, f'{pose_name}_{label}.csv')
    print(f'Running {pose_name} | {label} (kp={kp}, ki={ki}, kd={kd})')
    teleport(x, y, theta)
    time.sleep(0.3)

    logger = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'trial_logger', '--ros-args',
            '-p', f'output_path:={out_csv}',
            '-p', f'goal_x:={GOAL_X}',
            '-p', f'goal_y:={GOAL_Y}',
        ],
        start_new_session=True,
    )
    ctrl = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'go_to_goal', '--ros-args',
            '-r', '/turtle1/cmd_vel:=/cmd_vel_raw',
            '-p', f'goal_x:={GOAL_X}',
            '-p', f'goal_y:={GOAL_Y}',
            '-p', f'kp_ang:={kp}',
            '-p', f'ki_ang:={ki}',
            '-p', f'kd_ang:={kd}',
        ],
        start_new_session=True,
    )
    try:
        time.sleep(DURATION_SEC)
    finally:
        stop_proc(ctrl)
        stop_proc(logger)
    time.sleep(1.2)  # let plant_lag watchdog trip and ramp velocity fully to 0
    return out_csv


def plot_sweep(results: dict, title: str, out_png: str):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, (pose_name, runs) in zip(axes, results.items()):
        for label, csv_path in runs:
            m = compute_metrics(load_trial(csv_path))
            if m is None:
                continue
            ts = f"{m['turn_settling']:.2f}s" if not math.isnan(m['turn_settling']) else 'DNF'
            ov = f"{m['head_overshoot']:.2f}rad"
            ax.plot(m['act_times'], m['act_herrs'], label=f'{label} (ts={ts}, ov={ov})')
        ax.axhline(0.1, color='gray', linestyle=':', linewidth=0.8)
        ax.axhline(-0.1, color='gray', linestyle=':', linewidth=0.8)
        ax.set_title(f'{pose_name}: Heading Error vs Time')
        ax.set_xlabel('t (s)')
        ax.set_ylabel('heading error (rad)')
        ax.grid(True, alpha=0.4)
        ax.legend(fontsize=8)

    fig.suptitle(title)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    print(f'Saved {out_png}')


def main():
    os.makedirs(SWEEP_DIR, exist_ok=True)
    mode = sys.argv[1] if len(sys.argv) > 1 else 'kp'

    if mode == 'kp':
        cases = [(f'kp_{kp}', kp, 0.0, 0.0) for kp in (2.0, 4.0, 6.0, 10.0)]
        title = 'Step 3a: Kp Sweep (ki=0, kd=0)'
        out_png = os.path.join(SWEEP_DIR, 'sweep_kp.png')
    elif mode == 'kd':
        best_kp = float(sys.argv[2]) if len(sys.argv) > 2 else 6.0
        cases = [(f'kd_{kd}', best_kp, 0.0, kd) for kd in (0.0, 0.2, 0.5, 1.0)]
        title = f'Step 3b: Kd Sweep at kp={best_kp} (ki=0)'
        out_png = os.path.join(SWEEP_DIR, f'sweep_kd_kp{best_kp}.png')
    else:
        print('Usage: tune_sweep.py kp  OR  tune_sweep.py kd <best_kp>')
        sys.exit(1)

    results = {p: [] for p in SWEEP_POSES}
    for pose_name, pose in SWEEP_POSES.items():
        for label, kp, ki, kd in cases:
            csv_path = run_case(label, pose_name, pose, kp, ki, kd)
            results[pose_name].append((label, csv_path))

    plot_sweep(results, title, out_png)


if __name__ == '__main__':
    main()
