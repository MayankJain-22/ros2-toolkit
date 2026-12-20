import csv
import os

from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node
from turtlesim.msg import Pose


class TrialLogger(Node):
    """Logs turtle pose, goal, and commanded velocity to a CSV file."""

    def __init__(self):
        super().__init__('trial_logger')
        self.declare_parameter('output_path', 'trial.csv')
        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 8.0)

        output_path = self.get_parameter('output_path').value
        parent_dir = os.path.dirname(output_path)
        if parent_dir:
            os.makedirs(parent_dir, exist_ok=True)

        self._file = open(output_path, 'w', newline='')
        self._writer = csv.writer(self._file)
        self._writer.writerow(['t', 'x', 'y', 'theta', 'goal_x', 'goal_y', 'v', 'w'])

        self._latest_v = 0.0
        self._latest_w = 0.0

        self.create_subscription(Twist, '/turtle1/cmd_vel', self.on_cmd, 10)
        self.create_subscription(Pose, '/turtle1/pose', self.on_pose, 10)
        self.get_logger().info(f'Logging trial to {output_path}')

    def on_cmd(self, msg: Twist):
        self._latest_v = msg.linear.x
        self._latest_w = msg.angular.z

    def on_pose(self, msg: Pose):
        t = self.get_clock().now().nanoseconds / 1e9
        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value
        self._writer.writerow([
            f'{t:.6f}',
            f'{msg.x:.6f}',
            f'{msg.y:.6f}',
            f'{msg.theta:.6f}',
            f'{goal_x:.6f}',
            f'{goal_y:.6f}',
            f'{self._latest_v:.6f}',
            f'{self._latest_w:.6f}',
        ])

    def close(self):
        if not self._file.closed:
            self._file.flush()
            self._file.close()


def main(args=None):
    rclpy.init(args=args)
    node = TrialLogger()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.close()
        node.destroy_node()
        rclpy.try_shutdown()
