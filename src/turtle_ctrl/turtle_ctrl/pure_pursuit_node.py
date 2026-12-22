from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from turtle_ctrl.path_utils import (
    make_circle,
    make_rounded_square,
    make_square,
)

from turtle_ctrl.pure_pursuit import PurePursuit
from turtlesim.msg import Pose


class PurePursuitNode(Node):
    """Thin ROS 2 wrapper around PurePursuit with clean exit on completion."""

    def __init__(self):
        super().__init__('pure_pursuit_node')

        self.declare_parameter('path_type', 'square')
        self.declare_parameter('laps', 2)
        self.declare_parameter(
            'path', [2.0, 2.0, 8.0, 2.0, 8.0, 8.0, 2.0, 8.0, 2.0, 2.0]
        )
        self.declare_parameter('lookahead', 0.6)
        self.declare_parameter('v_cmd', 2.0)
        self.declare_parameter('w_max', 4.0)
        self.declare_parameter('tolerance', 0.1)

        path = self._build_path()
        self.ctrl = PurePursuit(
            path=path,
            lookahead=self.get_parameter('lookahead').value,
            v_cmd=self.get_parameter('v_cmd').value,
            w_max=self.get_parameter('w_max').value,
            tolerance=self.get_parameter('tolerance').value,
        )

        self.pose = None
        self.start_time = None
        self.finish_time = None
        self.finished = False

        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

    def _build_path(self) -> list[tuple[float, float]]:
        path_type = self.get_parameter('path_type').value
        laps = int(self.get_parameter('laps').value)

        if path_type == 'square':
            return make_square(laps=laps)
        if path_type == 'circle':
            return make_circle(5.5, 5.5, 3.0, n=120, laps=laps)
        if path_type == 'rounded_square':
            return make_rounded_square(2.0, 2.0, 8.0, 8.0, corner_r=0.6, laps=laps)
        if path_type == 'custom':
            raw = list(self.get_parameter('path').value)
            if len(raw) < 4 or len(raw) % 2 != 0:
                raise ValueError('custom path must have an even length >= 4')
            pts = []
            for i in range(0, len(raw), 2):
                x, y = float(raw[i]), float(raw[i + 1])
                if not (1.0 <= x <= 10.0 and 1.0 <= y <= 10.0):
                    raise ValueError(f'Path point ({x}, {y}) outside [1.0, 10.0]')
                pts.append((x, y))
            return pts
        raise ValueError(f'Unknown path_type: {path_type}')

    def pose_callback(self, msg: Pose):
        self.pose = msg

    def control_loop(self):
        if self.pose is None or self.finished:
            return

        now = self.get_clock().now()
        if self.start_time is None:
            self.start_time = now

        # Hold zero command for 0.3 s tail after completion so plant_lag ramps down
        if self.finish_time is not None:
            self.cmd_pub.publish(Twist())
            if (now - self.finish_time).nanoseconds / 1e9 >= 0.3:
                self.finished = True
            return

        v, w, done = self.ctrl.compute(self.pose.x, self.pose.y, self.pose.theta)
        if done:
            self.cmd_pub.publish(Twist())
            self.finish_time = now
            elapsed = (now - self.start_time).nanoseconds / 1e9
            self.get_logger().info(f'Path complete in {elapsed:.2f}s')
            return

        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuitNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
