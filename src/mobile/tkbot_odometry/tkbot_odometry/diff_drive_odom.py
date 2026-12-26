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

"""Pure-Python differential-drive wheel odometry integrator."""

import math
from typing import Optional, Tuple

from tk_utils.angles import wrap_angle


class DiffDriveOdometry:
    """Integrates wheel encoder angles into 2D pose and twist using midpoint heading."""

    def __init__(self, wheel_radius: float = 0.05, wheel_separation: float = 0.20) -> None:
        """Initialize kinematics parameters and pose state."""
        if wheel_radius <= 0.0 or wheel_separation <= 0.0:
            raise ValueError('wheel_radius and wheel_separation must be positive.')

        self.wheel_radius = wheel_radius
        self.wheel_separation = wheel_separation

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.v = 0.0
        self.w = 0.0

        self._prev_left: Optional[float] = None
        self._prev_right: Optional[float] = None

    def reset(self, x: float = 0.0, y: float = 0.0, theta: float = 0.0) -> None:
        """Reset pose, velocity, and stored wheel positions."""
        self.x = x
        self.y = y
        self.theta = wrap_angle(theta)
        self.v = 0.0
        self.w = 0.0
        self._prev_left = None
        self._prev_right = None

    def update(
        self,
        left_pos: float,
        right_pos: float,
        dt: float,
    ) -> Tuple[float, float, float, float, float]:
        """
        Update pose from absolute wheel angles (rad) and time step dt (s).

        Returns (x, y, theta, v, w).
        """
        if self._prev_left is None or self._prev_right is None:
            self._prev_left = left_pos
            self._prev_right = right_pos
            self.v = 0.0
            self.w = 0.0
            return self.x, self.y, self.theta, self.v, self.w

        d_left = left_pos - self._prev_left
        d_right = right_pos - self._prev_right
        self._prev_left = left_pos
        self._prev_right = right_pos

        return self.update_deltas(d_left, d_right, dt)

    def update_deltas(
        self,
        d_left: float,
        d_right: float,
        dt: float,
    ) -> Tuple[float, float, float, float, float]:
        """Integrate wheel angle increments (rad) over dt (s) using midpoint heading."""
        ds_left = self.wheel_radius * d_left
        ds_right = self.wheel_radius * d_right

        ds = 0.5 * (ds_right + ds_left)
        d_theta = (ds_right - ds_left) / self.wheel_separation

        theta_mid = self.theta + 0.5 * d_theta
        self.x += ds * math.cos(theta_mid)
        self.y += ds * math.sin(theta_mid)
        self.theta = wrap_angle(self.theta + d_theta)

        if dt > 0.0:
            self.v = ds / dt
            self.w = d_theta / dt
        else:
            self.v = 0.0
            self.w = 0.0

        return self.x, self.y, self.theta, self.v, self.w
