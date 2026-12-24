#!/usr/bin/env python3
"""Run Pure Pursuit L-sweep on 2-lap square and 1-lap circle."""

import math
import os
import signal
import subprocess
import time

OUT_DIR = 'results/p2/pure_pursuit'
LOOKAHEADS = [0.3, 0.6, 1.0, 1.5]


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


def run_case(
    path_type: str,
    laps: int,
    start_pose: tuple,
    lookahead: float,
    timeout_sec: float,
):
    x, y, theta = start_pose
    out_csv = os.path.join(OUT_DIR, f'{path_type}_L{lookahead:.1f}.csv')
    print(f'\n=== Running {path_type} | L={lookahead:.1f} -> {out_csv} ===')
    teleport(x, y, theta)
    time.sleep(0.3)

    logger = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'trial_logger', '--ros-args',
            '-p', f'output_path:={out_csv}',
        ],
        start_new_session=True,
    )
    ctrl = subprocess.Popen(
        [
            'ros2', 'run', 'turtle_ctrl', 'pure_pursuit_node', '--ros-args',
            '-r', '/turtle1/cmd_vel:=/cmd_vel_raw',
            '-p', f'path_type:={path_type}',
            '-p', f'laps:={laps}',
            '-p', f'lookahead:={lookahead}',
            '-p', 'v_cmd:=2.0',
            '-p', 'w_max:=4.0',
            '-p', 'tolerance:=0.1',
        ],
        start_new_session=True,
    )
    try:
        ctrl.wait(timeout=timeout_sec)
    except subprocess.TimeoutExpired:
        print(f'  -> {path_type} L={lookahead:.1f} timed out after {timeout_sec}s (DNF)')
    finally:
        if ctrl.poll() is None:
            stop_proc(ctrl)
        stop_proc(logger)
    time.sleep(1.2)  # let plant_lag watchdog fully zero out


def main():
    os.makedirs(OUT_DIR, exist_ok=True)
    for L in LOOKAHEADS:
        run_case('square', laps=2, start_pose=(2.0, 2.0, 0.0), lookahead=L, timeout_sec=45)
    for L in LOOKAHEADS:
        run_case(
            'circle',
            laps=1,
            start_pose=(8.5, 5.5, math.pi / 2.0),
            lookahead=L,
            timeout_sec=25,
        )
    print('\nAll 8 Pure Pursuit trials finished.')


if __name__ == '__main__':
    main()
