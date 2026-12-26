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

"""Unit tests for DiffDriveOdometry."""

import math

import pytest

from tkbot_odometry.diff_drive_odom import DiffDriveOdometry


def test_straight_line():
    """Equal wheel rotations advance along +x with zero heading change."""
    r = 0.05
    b = 0.20
    odom = DiffDriveOdometry(wheel_radius=r, wheel_separation=b)

    # First call latches initial encoder positions (even if non-zero)
    odom.update(10.0, 20.0, 0.0)

    # Move 1.0 m forward in 2.0 s -> d_phi = 1.0 / 0.05 = 20 rad
    d_phi = 1.0 / r
    x, y, theta, v, w = odom.update(10.0 + d_phi, 20.0 + d_phi, 2.0)

    assert x == pytest.approx(1.0, abs=1e-9)
    assert y == pytest.approx(0.0, abs=1e-9)
    assert theta == pytest.approx(0.0, abs=1e-9)
    assert v == pytest.approx(0.5, abs=1e-9)
    assert w == pytest.approx(0.0, abs=1e-9)


def test_in_place_spin():
    """Opposite wheel rotations turn in place with zero translation."""
    r = 0.05
    b = 0.20
    odom = DiffDriveOdometry(wheel_radius=r, wheel_separation=b)
    odom.update(0.0, 0.0, 0.0)

    # Quarter turn CCW: d_theta = pi/2 -> d_s_R = +b*pi/4, d_s_L = -b*pi/4
    target_yaw = math.pi / 2.0
    d_phi = (0.5 * b * target_yaw) / r
    x, y, theta, v, w = odom.update(-d_phi, d_phi, 1.0)

    assert x == pytest.approx(0.0, abs=1e-9)
    assert y == pytest.approx(0.0, abs=1e-9)
    assert theta == pytest.approx(target_yaw, abs=1e-9)
    assert v == pytest.approx(0.0, abs=1e-9)
    assert w == pytest.approx(target_yaw, abs=1e-9)


def test_circular_arc():
    """Quarter-circle arc of radius R=1.0 m lands at (1.0, 1.0, pi/2)."""
    r = 0.05
    b = 0.20
    radius = 1.0
    steps = 100
    d_theta_step = (math.pi / 2.0) / steps
    dt = 0.05

    # Arc lengths for outer (right) and inner (left) wheels
    ds_right = (radius + 0.5 * b) * d_theta_step
    ds_left = (radius - 0.5 * b) * d_theta_step
    d_phi_right = ds_right / r
    d_phi_left = ds_left / r

    odom = DiffDriveOdometry(wheel_radius=r, wheel_separation=b)
    left = 0.0
    right = 0.0
    odom.update(left, right, 0.0)

    for _ in range(steps):
        left += d_phi_left
        right += d_phi_right
        odom.update(left, right, dt)

    assert odom.x == pytest.approx(1.0, abs=1e-3)
    assert odom.y == pytest.approx(1.0, abs=1e-3)
    assert odom.theta == pytest.approx(math.pi / 2.0, abs=1e-9)


def test_angle_wrapping():
    """Full 360-degree spin wraps cleanly back to 0 rad."""
    r = 0.05
    b = 0.20
    odom = DiffDriveOdometry(wheel_radius=r, wheel_separation=b)
    odom.update(0.0, 0.0, 0.0)

    steps = 40
    d_theta = (2.0 * math.pi) / steps
    d_phi = (0.5 * b * d_theta) / r
    left = 0.0
    right = 0.0

    for _ in range(steps):
        left -= d_phi
        right += d_phi
        odom.update(left, right, 0.1)
        assert -math.pi <= odom.theta <= math.pi

    assert odom.theta == pytest.approx(0.0, abs=1e-9)
