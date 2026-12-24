from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node

from turtle_ctrl.goto_controller import GoToController

from turtle_ctrl.waypoint_tracker import WaypointTracker

from turtlesim.msg import Pose


class WaypointFollowerNode(Node):
    """Drives turtlesim through a sequence of waypoints and exits when done."""

    def __init__(self):
        super().__init__('waypoint_follower')

        self.declare_parameter(
            'waypoints', [8.0, 2.0, 8.0, 8.0, 2.0, 8.0, 2.0, 2.0]
        )
        self.declare_parameter('switch_radius', 0.5)
        self.declare_parameter('tolerance', 0.1)
        self.declare_parameter('laps', 2)
        self.declare_parameter('k_lin', 1.5)
        self.declare_parameter('v_max', 2.0)
        self.declare_parameter('w_max', 4.0)
        self.declare_parameter('kp_ang', 6.0)
        self.declare_parameter('ki_ang', 0.0)
        self.declare_parameter('kd_ang', 1.0)

        raw = list(self.get_parameter('waypoints').value)
        waypoints = self._validate_waypoints(raw)

        self.tracker = WaypointTracker(
            waypoints=waypoints,
            switch_radius=self.get_parameter('switch_radius').value,
            tolerance=self.get_parameter('tolerance').value,
            laps=self.get_parameter('laps').value,
        )
        self.ctrl = GoToController(
            k_lin=self.get_parameter('k_lin').value,
            v_max=self.get_parameter('v_max').value,
            w_max=self.get_parameter('w_max').value,
            kp_ang=self.get_parameter('kp_ang').value,
            ki_ang=self.get_parameter('ki_ang').value,
            kd_ang=self.get_parameter('kd_ang').value,
        )

        self.pose = None
        self.last_time = None
        self.start_time = None
        self.finished = False

        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

    @staticmethod
    def _validate_waypoints(raw: list) -> list[tuple[float, float]]:
        if not raw or len(raw) % 2 != 0:
            raise ValueError('waypoints must be a non-empty list with even length')
        waypoints = []
        for i in range(0, len(raw), 2):
            x, y = float(raw[i]), float(raw[i + 1])
            if not (1.0 <= x <= 10.0 and 1.0 <= y <= 10.0):
                raise ValueError(
                    f'Waypoint ({x}, {y}) is outside the safe window [1.0, 10.0]'
                )
            waypoints.append((x, y))
        return waypoints

    def pose_callback(self, msg: Pose):
        self.pose = msg

    def control_loop(self):
        if self.pose is None or self.finished:
            return

        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            self.start_time = now
            return

        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now
        elapsed = (now - self.start_time).nanoseconds / 1e9

        prev_idx = self.tracker.index
        prev_lap = self.tracker.lap
        changed = self.tracker.update(self.pose.x, self.pose.y)

        if changed:
            self.ctrl.reset()
            self.get_logger().info(
                f'Waypoint {prev_idx} (lap {prev_lap}) reached at t={elapsed:.2f}s'
            )

        if self.tracker.done:
            self.cmd_pub.publish(Twist())
            self.finished = True
            self.get_logger().info(
                f'Waypoint {prev_idx} (lap {prev_lap}) reached — '
                f'all laps complete in {elapsed:.2f}s'
            )
            return

        gx, gy = self.tracker.target
        v, w, _ = self.ctrl.compute(
            self.pose.x, self.pose.y, self.pose.theta, gx, gy, dt
        )
        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointFollowerNode()
    try:
        while rclpy.ok() and not node.finished:
            rclpy.spin_once(node, timeout_sec=0.05)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
