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

"""ROS 2 wheel odometry node computing /wheel/odom from /joint_states."""

import math
from typing import Optional

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from tkbot_odometry.diff_drive_odom import DiffDriveOdometry


class WheelOdomNode(Node):
    """Subscribes to JointState and publishes wheel odometry without TF."""

    def __init__(self) -> None:
        """Initialize parameters, integrator, subscriber, and publisher."""
        super().__init__('wheel_odom')

        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.20)
        self.declare_parameter('left_wheel_joint', 'left_wheel_joint')
        self.declare_parameter('right_wheel_joint', 'right_wheel_joint')
        self.declare_parameter('odom_frame_id', 'odom')
        self.declare_parameter('base_frame_id', 'base_footprint')
        self.declare_parameter('joint_states_topic', '/joint_states')
        self.declare_parameter('odom_topic', '/wheel/odom')

        wheel_radius = self.get_parameter('wheel_radius').value
        wheel_separation = self.get_parameter('wheel_separation').value
        self._left_joint = self.get_parameter('left_wheel_joint').value
        self._right_joint = self.get_parameter('right_wheel_joint').value
        self._odom_frame = self.get_parameter('odom_frame_id').value
        self._base_frame = self.get_parameter('base_frame_id').value
        joint_states_topic = self.get_parameter('joint_states_topic').value
        odom_topic = self.get_parameter('odom_topic').value

        self._odom = DiffDriveOdometry(
            wheel_radius=wheel_radius,
            wheel_separation=wheel_separation,
        )
        self._prev_stamp: Optional[float] = None

        # Non-zero diagonal covariances (row-major 6x6: x, y, z, roll, pitch, yaw)
        self._pose_cov = [0.0] * 36
        self._pose_cov[0] = 1e-3    # x
        self._pose_cov[7] = 1e-3    # y
        self._pose_cov[14] = 1e6    # z (unobserved)
        self._pose_cov[21] = 1e6    # roll (unobserved)
        self._pose_cov[28] = 1e6    # pitch (unobserved)
        self._pose_cov[35] = 1e-2   # yaw

        self._twist_cov = [0.0] * 36
        self._twist_cov[0] = 1e-3   # vx
        self._twist_cov[7] = 1e-4   # vy (non-holonomic constraint)
        self._twist_cov[14] = 1e6   # vz
        self._twist_cov[21] = 1e6   # vroll
        self._twist_cov[28] = 1e6   # vpitch
        self._twist_cov[35] = 1e-2  # vyaw

        self._pub = self.create_publisher(Odometry, odom_topic, 10)
        self._sub = self.create_subscription(
            JointState,
            joint_states_topic,
            self._on_joint_state,
            10,
        )

        self.get_logger().info(
            f'wheel_odom listening on {joint_states_topic} -> {odom_topic} '
            f'(r={wheel_radius}, b={wheel_separation})'
        )

    def _on_joint_state(self, msg: JointState) -> None:
        """Compute odometry update from named wheel joint positions."""
        try:
            left_idx = msg.name.index(self._left_joint)
            right_idx = msg.name.index(self._right_joint)
        except ValueError:
            return

        if left_idx >= len(msg.position) or right_idx >= len(msg.position):
            return

        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if self._prev_stamp is None:
            dt = 0.0
        else:
            dt = stamp_sec - self._prev_stamp
            if dt <= 0.0:
                return
        self._prev_stamp = stamp_sec

        x, y, theta, v, w = self._odom.update(
            msg.position[left_idx],
            msg.position[right_idx],
            dt,
        )

        odom_msg = Odometry()
        odom_msg.header.stamp = msg.header.stamp
        odom_msg.header.frame_id = self._odom_frame
        odom_msg.child_frame_id = self._base_frame

        odom_msg.pose.pose.position.x = x
        odom_msg.pose.pose.position.y = y
        odom_msg.pose.pose.position.z = 0.0
        odom_msg.pose.pose.orientation.z = math.sin(0.5 * theta)
        odom_msg.pose.pose.orientation.w = math.cos(0.5 * theta)
        odom_msg.pose.covariance = self._pose_cov

        odom_msg.twist.twist.linear.x = v
        odom_msg.twist.twist.linear.y = 0.0
        odom_msg.twist.twist.angular.z = w
        odom_msg.twist.covariance = self._twist_cov

        self._pub.publish(odom_msg)


def main(args=None) -> None:
    """Entry point for the wheel_odom node."""
    rclpy.init(args=args)
    node = WheelOdomNode()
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
