#!/usr/bin/env python3
# Copyright 2026 Mayank Jain
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Evaluate and plot wheel-only vs. EKF odometry drift from ROS 2 bags."""

import argparse
import csv
import math
import os
from typing import Dict, List, Tuple

import matplotlib.pyplot as plt
from nav_msgs.msg import Odometry
import numpy as np
from rclpy.serialization import deserialize_message
import rosbag2_py

TOPICS = ['/ground_truth', '/wheel/odom', '/odometry/filtered']


def wrap_angle(angle: np.ndarray) -> np.ndarray:
    """Wrap angle(s) in radians into [-pi, pi]."""
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def yaw_from_quat(z: float, w: float) -> float:
    """Extract planar yaw (rad) from a 2D quaternion (x=0, y=0, z, w)."""
    return 2.0 * math.atan2(z, w)


def load_bag_odometry(bag_path: str) -> Dict[str, np.ndarray]:
    """Read odometry topics from a rosbag2 directory into (N, 4) arrays [t, x, y, yaw]."""
    reader = rosbag2_py.SequentialReader()
    storage_options = rosbag2_py.StorageOptions(uri=bag_path, storage_id='')
    converter_options = rosbag2_py.ConverterOptions(
        input_serialization_format='cdr',
        output_serialization_format='cdr',
    )
    reader.open(storage_options, converter_options)
    reader.set_filter(rosbag2_py.StorageFilter(topics=TOPICS))

    data: Dict[str, List[Tuple[float, float, float, float]]] = {t: [] for t in TOPICS}
    while reader.has_next():
        topic, raw, _ = reader.read_next()
        if topic not in data:
            continue
        msg = deserialize_message(raw, Odometry)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        yaw = yaw_from_quat(msg.pose.pose.orientation.z, msg.pose.pose.orientation.w)
        data[topic].append((stamp, x, y, yaw))

    arrays: Dict[str, np.ndarray] = {}
    for topic, rows in data.items():
        if len(rows) < 2:
            raise RuntimeError(f'Topic {topic} in {bag_path} has fewer than 2 messages.')
        arr = np.array(rows, dtype=float)
        # Sort by timestamp and drop duplicates
        _, unique_idx = np.unique(arr[:, 0], return_index=True)
        arrays[topic] = arr[unique_idx]
    return arrays


def align_to_start(traj: np.ndarray) -> np.ndarray:
    """Shift trajectory so its first sample lies at (x=0, y=0, yaw=0)."""
    x0, y0, yaw0 = traj[0, 1], traj[0, 2], traj[0, 3]
    dx = traj[:, 1] - x0
    dy = traj[:, 2] - y0
    c = math.cos(yaw0)
    s = math.sin(yaw0)

    aligned = np.empty_like(traj)
    aligned[:, 0] = traj[:, 0]
    aligned[:, 1] = dx * c + dy * s
    aligned[:, 2] = -dx * s + dy * c
    aligned[:, 3] = wrap_angle(traj[:, 3] - yaw0)
    return aligned


def compute_metrics(
    gt: np.ndarray,
    est: np.ndarray,
) -> Tuple[dict, np.ndarray, np.ndarray]:
    """Interpolate est onto gt timestamps and compute unwrapped drift metrics."""
    t_start = max(gt[0, 0], est[0, 0])
    t_end = min(gt[-1, 0], est[-1, 0])
    mask = (gt[:, 0] >= t_start) & (gt[:, 0] <= t_end)
    gt_win = align_to_start(gt[mask])

    est_aligned = align_to_start(est[est[:, 0] >= t_start])
    t_ref = gt_win[:, 0]

    est_x = np.interp(t_ref, est_aligned[:, 0], est_aligned[:, 1])
    est_y = np.interp(t_ref, est_aligned[:, 0], est_aligned[:, 2])
    est_yaw = np.interp(t_ref, est_aligned[:, 0], np.unwrap(est_aligned[:, 3]))

    pos_err = np.hypot(est_x - gt_win[:, 1], est_y - gt_win[:, 2])
    yaw_err = np.abs(est_yaw - np.unwrap(gt_win[:, 3]))

    path_len = float(np.sum(np.hypot(np.diff(gt_win[:, 1]), np.diff(gt_win[:, 2]))))
    final_pos = float(pos_err[-1])
    final_yaw_deg = float(math.degrees(yaw_err[-1]))
    pos_rmse = float(np.sqrt(np.mean(pos_err ** 2)))
    err_per_m = final_pos / path_len if path_len > 0.0 else 0.0

    metrics = {
        'path_len_m': path_len,
        'final_pos_err_m': final_pos,
        'final_yaw_err_deg': final_yaw_deg,
        'pos_rmse_m': pos_rmse,
        'err_per_m': err_per_m,
    }
    return metrics, t_ref - t_ref[0], pos_err


def main() -> None:
    """Analyze bags, write CSV + Markdown table, and save comparison plots."""
    parser = argparse.ArgumentParser(description='Analyze P4 odometry drift bags.')
    parser.add_argument('bags', nargs='+', help='Paths to rosbag2 directories.')
    parser.add_argument('--out-dir', default='results/p4', help='Output directory.')
    args = parser.parse_args()

    os.makedirs(args.out_dir, exist_ok=True)
    n_runs = len(args.bags)

    fig_traj, axes_traj = plt.subplots(
        1, n_runs, figsize=(5.5 * n_runs, 5.2), squeeze=False
    )
    fig_err, axes_err = plt.subplots(
        1, n_runs, figsize=(5.5 * n_runs, 4.0), squeeze=False
    )

    rows = []
    for idx, bag_path in enumerate(args.bags):
        run_name = os.path.basename(os.path.normpath(bag_path))
        data = load_bag_odometry(bag_path)

        gt = data['/ground_truth']
        wheel = data['/wheel/odom']
        ekf = data['/odometry/filtered']

        w_metrics, t_w, err_w = compute_metrics(gt, wheel)
        e_metrics, t_e, err_e = compute_metrics(gt, ekf)

        rows.append({'run': run_name, 'source': 'wheel_only', **w_metrics})
        rows.append({'run': run_name, 'source': 'ekf', **e_metrics})

        # Plot aligned trajectories
        t_start = max(gt[0, 0], wheel[0, 0], ekf[0, 0])
        gt_a = align_to_start(gt[gt[:, 0] >= t_start])
        wh_a = align_to_start(wheel[wheel[:, 0] >= t_start])
        ek_a = align_to_start(ekf[ekf[:, 0] >= t_start])

        ax = axes_traj[0, idx]
        ax.plot(gt_a[:, 1], gt_a[:, 2], 'k-', lw=2.0, label='Ground Truth')
        ax.plot(wh_a[:, 1], wh_a[:, 2], 'r--', lw=1.5, label='Wheel Odom (noisy)')
        ax.plot(ek_a[:, 1], ek_a[:, 2], 'b-', lw=1.5, label='EKF Filtered')
        ax.scatter([0.0], [0.0], c='green', s=40, zorder=5, label='Start')
        ax.set_title(f'{run_name} (L={w_metrics["path_len_m"]:.1f} m)')
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax.axis('equal')
        ax.grid(True, alpha=0.3)
        if idx == 0:
            ax.legend(loc='best', fontsize=8)

        # Plot position error over time
        ax_e = axes_err[0, idx]
        ax_e.plot(t_w, err_w, 'r--', lw=1.5, label='Wheel Odom')
        ax_e.plot(t_e, err_e, 'b-', lw=1.5, label='EKF Filtered')
        ax_e.set_title(f'{run_name}: Position Error vs Time')
        ax_e.set_xlabel('Time (s)')
        ax_e.set_ylabel('Position error (m)')
        ax_e.grid(True, alpha=0.3)
        if idx == 0:
            ax_e.legend(loc='best', fontsize=8)

    fig_traj.tight_layout()
    traj_png = os.path.join(args.out_dir, 'p4_trajectories.png')
    fig_traj.savefig(traj_png, dpi=150)

    fig_err.tight_layout()
    err_png = os.path.join(args.out_dir, 'p4_position_error.png')
    fig_err.savefig(err_png, dpi=150)

    # Save CSV
    csv_path = os.path.join(args.out_dir, 'drift_metrics.csv')
    fieldnames = [
        'run', 'source', 'path_len_m',
        'final_pos_err_m', 'final_yaw_err_deg', 'pos_rmse_m', 'err_per_m',
    ]
    with open(csv_path, 'w', newline='') as f:
        writer = csv.DictWriter(f, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)

    # Build Markdown table with per-source means
    header = (
        '| Run | Estimator | Distance (m) | Final Pos Err (m) '
        '| Final Yaw Err (deg) | Pos RMSE (m) | Error / m (m/m) |'
    )
    lines = [
        '# P4 Drift Report: Wheel-Only vs. EKF',
        '',
        header,
        '|---|---|---:|---:|---:|---:|---:|',
    ]
    for r in rows:
        lines.append(
            f'| {r["run"]} | {r["source"]} | {r["path_len_m"]:.2f} '
            f'| {r["final_pos_err_m"]:.3f} | {r["final_yaw_err_deg"]:.2f} '
            f'| {r["pos_rmse_m"]:.3f} | {r["err_per_m"]:.4f} |'
        )

    for src in ('wheel_only', 'ekf'):
        sub = [r for r in rows if r['source'] == src]
        lines.append(
            f'| **Mean** | **{src}** '
            f'| **{np.mean([r["path_len_m"] for r in sub]):.2f}** '
            f'| **{np.mean([r["final_pos_err_m"] for r in sub]):.3f}** '
            f'| **{np.mean([r["final_yaw_err_deg"] for r in sub]):.2f}** '
            f'| **{np.mean([r["pos_rmse_m"] for r in sub]):.3f}** '
            f'| **{np.mean([r["err_per_m"] for r in sub]):.4f}** |'
        )

    md_text = '\n'.join(lines) + '\n'
    md_path = os.path.join(args.out_dir, 'drift_report.md')
    with open(md_path, 'w') as f:
        f.write(md_text)

    print(md_text)
    print(f'Saved: {traj_png}, {err_png}, {csv_path}, {md_path}')


if __name__ == '__main__':
    main()
