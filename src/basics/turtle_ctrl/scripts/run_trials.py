#!/usr/bin/env python3
"""Automate 10 start poses x 2 controller configs and record CSVs."""

import os
import signal
import subprocess
import time

GOAL_X, GOAL_Y = 8.0, 8.0
TRIAL_DIR = 'results/p2/trials'
TRIAL_DURATION_SEC = 10.0

# 10 start poses: (x, y, theta) — poses 09 & 10 nudged 0.02 rad off exact pi
POSES = [
    (2.0, 2.0, 0.785),     # 01: facing goal
    (2.0, 8.0, 0.0),       # 02: straight horizontal
    (8.0, 2.0, 1.571),     # 03: straight vertical
    (2.0, 5.0, 0.0),       # 04: slight left turn
    (5.0, 2.0, 1.571),     # 05: slight right turn
    (2.0, 8.0, -1.571),    # 06: 90 deg off (facing down)
    (8.0, 2.0, 0.0),       # 07: 90 deg off (facing right)
    (5.5, 5.5, -0.785),    # 08: 90 deg off diagonal
    (4.0, 4.0, -2.336),    # 09: directly behind (~-134 deg)
    (3.0, 8.0, 3.12),      # 10: directly behind (~179 deg)
]

# Updated PID gains for the two configs: "p_only" (P-only) and "tuned" (P+D)
CONFIGS = {
    'p_only': {'kp_ang': 6.0, 'ki_ang': 0.0, 'kd_ang': 0.0},
    'tuned':  {'kp_ang': 6.0, 'ki_ang': 0.0, 'kd_ang': 1.0},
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
    """Send SIGINT to the whole process group so child ROS nodes exit cleanly."""
    try:
        os.killpg(proc.pid, signal.SIGINT)
        proc.wait(timeout=5)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)
        proc.wait()
    except ProcessLookupError:
        pass


def run_one(mode: str, idx: int, pose, gains: dict):
    x, y, theta = pose
    out_csv = os.path.join(TRIAL_DIR, f'{mode}_trial_{idx:02d}.csv')
    print(f'Running {mode} trial {idx:02d} from ({x}, {y}, {theta:.2f}) -> {out_csv}')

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
            '-p', f"kp_ang:={gains['kp_ang']}",
            '-p', f"ki_ang:={gains['ki_ang']}",
            '-p', f"kd_ang:={gains['kd_ang']}",
        ],
        start_new_session=True,
    )

    try:
        time.sleep(TRIAL_DURATION_SEC)
    finally:
        stop_proc(ctrl)
        stop_proc(logger)
    time.sleep(1.2)  # let plant_lag watchdog trip and ramp velocity fully to 0


def main():
    os.makedirs(TRIAL_DIR, exist_ok=True)
    for mode, gains in CONFIGS.items():
        for idx, pose in enumerate(POSES, start=1):
            run_one(mode, idx, pose, gains)
    print('All 20 trials finished.')


if __name__ == '__main__':
    main()
