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

"""Unit tests for scan_utils."""

import math

import pytest

from tkbot_odometry.scan_utils import sector_min_range


def test_ignores_inf_nan_and_out_of_bounds():
    """Invalid values (inf, nan, below min, above max) are rejected."""
    ranges = [float('nan'), float('inf'), -float('inf'), 0.05, 12.0, 1.5, 2.0]
    res = sector_min_range(
        ranges=ranges,
        angle_min=-0.3,
        angle_increment=0.1,
        sector_start=-0.3,
        sector_end=0.3,
        range_min=0.12,
        range_max=10.0,
    )
    assert res == pytest.approx(1.5)


def test_returns_none_when_sector_empty():
    """Returns None if no valid beams fall inside the requested sector."""
    ranges = [float('inf')] * 10
    res = sector_min_range(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=0.2,
        sector_start=-0.5,
        sector_end=0.5,
        range_min=0.12,
        range_max=10.0,
    )
    assert res is None


def test_selects_front_and_right_sectors_independently():
    """Front (0 rad) and right (-pi/2 rad) sectors isolate their own obstacles."""
    n = 360
    inc = 2.0 * math.pi / n
    ranges = [5.0] * n

    # Angle 0 is index 180 when angle_min = -pi; -pi/2 is index 90
    ranges[180] = 0.8   # front
    ranges[90] = 0.4    # right

    front = sector_min_range(ranges, -math.pi, inc, -0.4, 0.4, 0.12, 10.0)
    right = sector_min_range(ranges, -math.pi, inc, -1.9, -1.2, 0.12, 10.0)

    assert front == pytest.approx(0.8)
    assert right == pytest.approx(0.4)


def test_handles_sector_wrapping_across_pi():
    """Rear sector wrapping across +/-pi finds the minimum range."""
    ranges = [0.6, 5.0, 5.0, 0.9]
    # Angles: -pi, -pi/2, 0, +pi/2
    res = sector_min_range(
        ranges=ranges,
        angle_min=-math.pi,
        angle_increment=math.pi / 2.0,
        sector_start=2.5,
        sector_end=-2.5,
        range_min=0.12,
        range_max=10.0,
    )
    assert res == pytest.approx(0.6)
