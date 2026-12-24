#!/usr/bin/env python3
"""Run 2-lap square trials for switch_radius = 0.1, 0.5, 1.0."""

import os
import signal
import subprocess
import time

OUT_DIR = 'results/p2/waypoints'
RADII = [0.1, 0.5, 1.0]
SQUARE = '[8.0, 2.0, 8.0, 8.0, 2.0, 8.0, 2.0, 2.0]'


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


def run_radius(r: float):
    out_csv = os.path.join(OUT_DIR, f'wp_r{r:.1f}.csv')
    print(f'\n=== Running switch_radius = {r:.1f} -> {out_csv} ===')
    teleport(2.0, 2.0, 0.0)
    time.sleep(0.3)

    logger = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'trial_logger', '--ros-args',
            '-p', f'output_path:={out_csv}',
        ],
        start_new_session=True,
    )
    follower = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'waypoint_follower', '--ros-args',
            '-r', '/turtle1/cmd_vel:=/cmd_vel_raw',
            '-p', f'waypoints:={SQUARE}',
            '-p', f'switch_radius:={r}',
            '-p', 'tolerance:=0.1',
            '-p', 'laps:=2',
        ],
        start_new_session=True,
    )
    try:
        follower.wait(timeout=90)
        time.sleep(0.5)  # capture final stop
    finally:
        if follower.poll() is None:
            stop_proc(follower)
        stop_proc(logger)
    time.sleep(1.2)  # let plant_lag watchdog fully zero out


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    for r in RADII:
        run_radius(r)
    print('\nAll 3 waypoint trials finished.')


if __name__ == '__main__':
    main()
