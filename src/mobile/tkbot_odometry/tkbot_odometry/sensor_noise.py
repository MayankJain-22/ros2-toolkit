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

"""ROS 2 node injecting repeatable noise into wheel joint states and IMU data."""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState

from tkbot_odometry.noise_models import ImuNoiseModel, WheelNoiseModel


class SensorNoiseNode(Node):
    """Republishes /joint_states and /imu with configurable noise and bias."""

    def __init__(self) -> None:
        """Declare parameters, initialize noise models, and set up pub/sub."""
        super().__init__('sensor_noise')

        self.declare_parameter('seed', 42)
        self.declare_parameter('left_wheel_joint', 'left_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'right_wheel_joint')
        self.declare_parameter('left_wheel_scale', 1.015)
        self.declare_parameter('right_wheel_scale', 0.985)
        self.declare_parameter('wheel_angle_noise_std', 0.002)
        self.declare_parameter('imu_gyro_bias_z', 0.002)
        self.declare_parameter('imu_gyro_noise_std', 0.005)
        self.declare_parameter('joint_states_in', '/joint_states')
        self.declare_parameter('joint_states_out', '/joint_states/noisy')
        self.declare_parameter('imu_in', '/imu')
        self.declare_parameter('imu_out', '/imu/noisy')

        seed = int(self.get_parameter('seed').value)
        self._left_joint = self.get_parameter('left_wheel_joint').value
        self._right_joint = self.get_parameter('right_wheel_joint').value

        self._wheel_noise = WheelNoiseModel(
            left_scale=self.get_parameter('left_wheel_scale').value,
            right_scale=self.get_parameter('right_wheel_scale').value,
            angle_noise_std=self.get_parameter('wheel_angle_noise_std').value,
            seed=seed,
        )
        self._imu_noise = ImuNoiseModel(
            gyro_bias_z=self.get_parameter('imu_gyro_bias_z').value,
            gyro_noise_std=self.get_parameter('imu_gyro_noise_std').value,
            seed=seed + 1,
        )

        js_in = self.get_parameter('joint_states_in').value
        js_out = self.get_parameter('joint_states_out').value
        imu_in = self.get_parameter('imu_in').value
        imu_out = self.get_parameter('imu_out').value

        self._js_pub = self.create_publisher(JointState, js_out, 10)
        self._imu_pub = self.create_publisher(Imu, imu_out, 10)

        self._js_sub = self.create_subscription(
            JointState, js_in, self._on_joint_state, 10
        )
        self._imu_sub = self.create_subscription(
            Imu, imu_in, self._on_imu, 10
        )

        self.get_logger().info(
            f'sensor_noise active (seed={seed}): '
            f'{js_in}->{js_out}, {imu_in}->{imu_out}'
        )

    def _on_joint_state(self, msg: JointState) -> None:
        """Corrupt named wheel joint positions and republish."""
        try:
            left_idx = msg.name.index(self._left_joint)
            right_idx = msg.name.index(self._right_joint)
        except ValueError:
            return

        if left_idx >= len(msg.position) or right_idx >= len(msg.position):
            return

        noisy_left, noisy_right = self._wheel_noise.apply(
            msg.position[left_idx],
            msg.position[right_idx],
        )

        out = JointState()
        out.header = msg.header
        out.name = list(msg.name)
        out.position = list(msg.position)
        out.velocity = list(msg.velocity)
        out.effort = list(msg.effort)
        out.position[left_idx] = noisy_left
        out.position[right_idx] = noisy_right

        self._js_pub.publish(out)

    def _on_imu(self, msg: Imu) -> None:
        """Add bias/noise to IMU angular velocity and populate covariances."""
        wx, wy, wz = self._imu_noise.apply_angular_velocity(
            msg.angular_velocity.x,
            msg.angular_velocity.y,
            msg.angular_velocity.z,
        )
        g_var = self._imu_noise.gyro_variance

        out = Imu()
        out.header = msg.header
        out.orientation = msg.orientation
        out.orientation_covariance = [
            1e-2, 0.0, 0.0,
            0.0, 1e-2, 0.0,
            0.0, 0.0, 1e-2,
        ]
        out.angular_velocity.x = wx
        out.angular_velocity.y = wy
        out.angular_velocity.z = wz
        out.angular_velocity_covariance = [
            g_var, 0.0, 0.0,
            0.0, g_var, 0.0,
            0.0, 0.0, g_var,
        ]
        out.linear_acceleration = msg.linear_acceleration
        out.linear_acceleration_covariance = [
            1e-2, 0.0, 0.0,
            0.0, 1e-2, 0.0,
            0.0, 0.0, 1e-2,
        ]

        self._imu_pub.publish(out)


def main(args=None) -> None:
    """Entry point for the sensor_noise node."""
    rclpy.init(args=args)
    node = SensorNoiseNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
