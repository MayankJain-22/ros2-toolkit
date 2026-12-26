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

"""Pure-Python deterministic noise models for wheel encoders and IMU."""

import random
from typing import Optional, Tuple


class WheelNoiseModel:
    """Adds scale error and Gaussian increment noise to wheel encoder positions."""

    def __init__(
        self,
        left_scale: float = 1.015,
        right_scale: float = 0.985,
        angle_noise_std: float = 0.002,
        seed: int = 42,
    ) -> None:
        """Initialize scale factors, increment noise std (rad), and RNG seed."""
        if angle_noise_std < 0.0:
            raise ValueError('angle_noise_std must be non-negative.')

        self.left_scale = left_scale
        self.right_scale = right_scale
        self.angle_noise_std = angle_noise_std
        self._rng = random.Random(seed)

        self._prev_left: Optional[float] = None
        self._prev_right: Optional[float] = None
        self._noisy_left = 0.0
        self._noisy_right = 0.0

    def apply(self, left_pos: float, right_pos: float) -> Tuple[float, float]:
        """Corrupt wheel angle increments and return accumulated noisy positions."""
        if self._prev_left is None or self._prev_right is None:
            self._prev_left = left_pos
            self._prev_right = right_pos
            self._noisy_left = left_pos
            self._noisy_right = right_pos
            return self._noisy_left, self._noisy_right

        d_left = left_pos - self._prev_left
        d_right = right_pos - self._prev_right
        self._prev_left = left_pos
        self._prev_right = right_pos

        if abs(d_left) > 1e-9:
            noise_l = self._rng.gauss(0.0, self.angle_noise_std)
            self._noisy_left += self.left_scale * d_left + noise_l
        if abs(d_right) > 1e-9:
            noise_r = self._rng.gauss(0.0, self.angle_noise_std)
            self._noisy_right += self.right_scale * d_right + noise_r

        return self._noisy_left, self._noisy_right


class ImuNoiseModel:
    """Adds constant yaw-rate bias and Gaussian noise to IMU angular velocity."""

    def __init__(
        self,
        gyro_bias_z: float = 0.002,
        gyro_noise_std: float = 0.005,
        seed: int = 43,
    ) -> None:
        """Initialize gyro bias (rad/s), noise std (rad/s), and RNG seed."""
        if gyro_noise_std < 0.0:
            raise ValueError('gyro_noise_std must be non-negative.')

        self.gyro_bias_z = gyro_bias_z
        self.gyro_noise_std = gyro_noise_std
        self._rng = random.Random(seed)

    @property
    def gyro_variance(self) -> float:
        """Return non-zero angular velocity variance for ROS Imu covariance."""
        return max(self.gyro_noise_std ** 2, 1e-6)

    def apply_angular_velocity(
        self,
        wx: float,
        wy: float,
        wz: float,
    ) -> Tuple[float, float, float]:
        """Return noisy angular velocity (wx, wy, wz) in rad/s."""
        noisy_x = wx + self._rng.gauss(0.0, self.gyro_noise_std)
        noisy_y = wy + self._rng.gauss(0.0, self.gyro_noise_std)
        noisy_z = wz + self.gyro_bias_z + self._rng.gauss(0.0, self.gyro_noise_std)
        return noisy_x, noisy_y, noisy_z
