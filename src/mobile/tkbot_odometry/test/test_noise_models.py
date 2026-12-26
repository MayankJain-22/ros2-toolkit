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

"""Unit tests for WheelNoiseModel and ImuNoiseModel."""

import pytest

from tkbot_odometry.noise_models import ImuNoiseModel, WheelNoiseModel


def test_wheel_noise_repeatable_with_same_seed():
    """Identical seeds and inputs produce bit-for-bit identical wheel outputs."""
    m1 = WheelNoiseModel(left_scale=1.02, right_scale=0.98, angle_noise_std=0.005, seed=123)
    m2 = WheelNoiseModel(left_scale=1.02, right_scale=0.98, angle_noise_std=0.005, seed=123)

    inputs = [(0.1 * i, 0.1 * i) for i in range(50)]
    out1 = [m1.apply(l_pos, r_pos) for l_pos, r_pos in inputs]
    out2 = [m2.apply(l_pos, r_pos) for l_pos, r_pos in inputs]

    assert out1 == out2


def test_wheel_noise_differs_with_different_seed():
    """Different seeds produce different noisy trajectories."""
    m1 = WheelNoiseModel(angle_noise_std=0.01, seed=1)
    m2 = WheelNoiseModel(angle_noise_std=0.01, seed=2)

    m1.apply(0.0, 0.0)
    m2.apply(0.0, 0.0)
    assert m1.apply(1.0, 1.0) != m2.apply(1.0, 1.0)


def test_wheel_scale_error_and_standstill():
    """Zero-noise scale error is exact and standstill adds no drift."""
    model = WheelNoiseModel(left_scale=1.05, right_scale=0.95, angle_noise_std=0.0, seed=7)
    assert model.apply(0.0, 0.0) == (0.0, 0.0)

    left, right = model.apply(2.0, 2.0)
    assert left == pytest.approx(2.10, abs=1e-9)
    assert right == pytest.approx(1.90, abs=1e-9)

    # Standstill with non-zero noise_std should not random-walk
    noisy = WheelNoiseModel(angle_noise_std=0.05, seed=7)
    noisy.apply(1.0, 1.0)
    assert noisy.apply(1.0, 1.0) == (1.0, 1.0)


def test_imu_noise_repeatable_and_biased():
    """IMU noise is repeatable for the same seed and reflects configured bias."""
    m1 = ImuNoiseModel(gyro_bias_z=0.01, gyro_noise_std=0.005, seed=99)
    m2 = ImuNoiseModel(gyro_bias_z=0.01, gyro_noise_std=0.005, seed=99)

    samples1 = [m1.apply_angular_velocity(0.0, 0.0, 0.0) for _ in range(500)]
    samples2 = [m2.apply_angular_velocity(0.0, 0.0, 0.0) for _ in range(500)]
    assert samples1 == samples2

    mean_wz = sum(s[2] for s in samples1) / len(samples1)
    assert mean_wz == pytest.approx(0.01, abs=0.002)
    assert m1.gyro_variance == pytest.approx(0.005 ** 2, abs=1e-12)
