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

"""Lidar right-wall follower publishing TwistStamped with a scan watchdog."""

import math
from typing import Optional

from geometry_msgs.msg import TwistStamped
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan

from tk_utils.pid import PID
from tkbot_odometry.scan_utils import sector_min_range

STATE_FIND_WALL = 'FIND_WALL'
STATE_FOLLOW_WALL = 'FOLLOW_WALL'
STATE_TURN_LEFT = 'TURN_LEFT'


class WallFollowerNode(Node):
    """State-machine wall follower using PID on right-side lidar distance."""

    def __init__(self) -> None:
        """Initialize parameters, PID controller, pub/sub, and watchdog timer."""
        super().__init__('wall_follower')

        self.declare_parameter('scan_topic', '/scan')
        self.declare_parameter('cmd_vel_topic', '/diff_drive_controller/cmd_vel')
        self.declare_parameter('target_dist', 0.65)
        self.declare_parameter('front_stop_dist', 0.65)
        self.declare_parameter('front_clear_dist', 0.85)
        self.declare_parameter('wall_detect_dist', 1.2)
        self.declare_parameter('forward_speed', 0.25)
        self.declare_parameter('turn_speed', 0.7)
        self.declare_parameter('max_angular_speed', 1.0)
        self.declare_parameter('kp', 1.5)
        self.declare_parameter('ki', 0.0)
        self.declare_parameter('kd', 0.4)
        self.declare_parameter('scan_timeout', 0.5)

        scan_topic = self.get_parameter('scan_topic').value
        cmd_topic = self.get_parameter('cmd_vel_topic').value
        self._target_dist = self.get_parameter('target_dist').value
        self._front_stop = self.get_parameter('front_stop_dist').value
        self._front_clear = self.get_parameter('front_clear_dist').value
        self._wall_detect = self.get_parameter('wall_detect_dist').value
        self._v_fwd = self.get_parameter('forward_speed').value
        self._w_turn = self.get_parameter('turn_speed').value
        self._w_max = self.get_parameter('max_angular_speed').value
        self._scan_timeout = self.get_parameter('scan_timeout').value

        self._pid = PID(
            kp=self.get_parameter('kp').value,
            ki=self.get_parameter('ki').value,
            kd=self.get_parameter('kd').value,
            out_min=-self._w_max,
            out_max=self._w_max,
        )

        self._state = STATE_FIND_WALL
        self._last_scan_time: Optional[float] = None
        self._prev_ctrl_time: Optional[float] = None
        self._timed_out = False

        self._pub = self.create_publisher(TwistStamped, cmd_topic, 10)
        self._sub = self.create_subscription(LaserScan, scan_topic, self._on_scan, 10)
        self._watchdog = self.create_timer(0.1, self._on_watchdog)

        self.get_logger().info(
            f'wall_follower ready: {scan_topic} -> {cmd_topic} '
            f'(target={self._target_dist} m)'
        )

    def _now_sec(self) -> float:
        """Return current ROS clock time in seconds."""
        return self.get_clock().now().nanoseconds * 1e-9

    def _publish_cmd(self, linear_x: float, angular_z: float) -> None:
        """Publish a stamped velocity command."""
        msg = TwistStamped()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = 'base_footprint'
        msg.twist.linear.x = float(linear_x)
        msg.twist.angular.z = float(angular_z)
        self._pub.publish(msg)

    def _set_state(self, new_state: str) -> None:
        """Transition state, logging changes and resetting PID on mode switch."""
        if new_state != self._state:
            self.get_logger().info(f'State: {self._state} -> {new_state}')
            self._state = new_state
            self._pid.reset()

    def _on_scan(self, msg: LaserScan) -> None:
        """Update state machine from LaserScan sectors and publish cmd_vel."""
        now = self._now_sec()
        self._last_scan_time = now
        self._timed_out = False

        dt = 0.0 if self._prev_ctrl_time is None else max(now - self._prev_ctrl_time, 0.0)
        self._prev_ctrl_time = now

        # Front: [-35 deg, +35 deg], Right: [-110 deg, -50 deg], Front-right: [-55 deg, -25 deg]
        front = sector_min_range(
            msg.ranges, msg.angle_min, msg.angle_increment,
            math.radians(-35.0), math.radians(35.0),
            msg.range_min, msg.range_max,
        )
        right = sector_min_range(
            msg.ranges, msg.angle_min, msg.angle_increment,
            math.radians(-110.0), math.radians(-50.0),
            msg.range_min, msg.range_max,
        )

        front_dist = front if front is not None else float('inf')

        # State transitions
        if self._state == STATE_TURN_LEFT:
            if front_dist > self._front_clear:
                if right is not None and right < self._wall_detect:
                    self._set_state(STATE_FOLLOW_WALL)
                else:
                    self._set_state(STATE_FIND_WALL)
        else:
            if front_dist < self._front_stop:
                self._set_state(STATE_TURN_LEFT)
            elif self._state == STATE_FIND_WALL:
                if right is not None and right < self._wall_detect:
                    self._set_state(STATE_FOLLOW_WALL)
            elif self._state == STATE_FOLLOW_WALL:
                if right is None or right > self._wall_detect * 1.5:
                    self._set_state(STATE_FIND_WALL)

        # Control outputs
        if self._state == STATE_TURN_LEFT:
            self._publish_cmd(0.0, self._w_turn)
        elif self._state == STATE_FOLLOW_WALL and right is not None:
            error = self._target_dist - right
            w = self._pid.update(error, dt) if dt > 0.0 else 0.0
            # Slow down gently when steering hard (e.g., rounding corners)
            v = self._v_fwd * max(0.3, 1.0 - 0.5 * abs(w) / self._w_max)
            self._publish_cmd(v, w)
        else:
            # FIND_WALL: gently arc right to locate or re-acquire the wall
            self._publish_cmd(self._v_fwd, 0.00)

    def _on_watchdog(self) -> None:
        """Stop the robot if scans have not arrived within scan_timeout."""
        if self._last_scan_time is None:
            return
        if self._now_sec() - self._last_scan_time > self._scan_timeout:
            if not self._timed_out:
                self.get_logger().warn('Scan timeout: stopping robot.')
                self._timed_out = True
            self._publish_cmd(0.0, 0.0)


def main(args=None) -> None:
    """Entry point for the wall_follower node."""
    rclpy.init(args=args)
    node = WallFollowerNode()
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
