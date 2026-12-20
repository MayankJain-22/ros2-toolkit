import math

from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from turtle_ctrl.pid import PID
from turtlesim.msg import Pose


class GoToGoalNode(Node):
    """Go-to-goal controller using a PID heading loop and clamped velocities."""

    def __init__(self):
        super().__init__('go_to_goal')

        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 8.0)
        self.declare_parameter('k_lin', 1.5)
        self.declare_parameter('kp_ang', 6.0)
        self.declare_parameter('ki_ang', 0.0)
        self.declare_parameter('kd_ang', 0.2)
        self.declare_parameter('v_max', 2.0)
        self.declare_parameter('w_max', 4.0)
        self.declare_parameter('tolerance', 0.1)

        self.ang_pid = PID(
            kp=self.get_parameter('kp_ang').value,
            ki=self.get_parameter('ki_ang').value,
            kd=self.get_parameter('kd_ang').value,
            out_min=-self.get_parameter('w_max').value,
            out_max=self.get_parameter('w_max').value,
            integral_limit=1.0,
        )

        self.pose = None
        self.reached = False
        self.last_time = None

        self.add_on_set_parameters_callback(self.on_params_changed)

        self.pose_sub = self.create_subscription(
            Pose, '/turtle1/pose', self.pose_callback, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.timer = self.create_timer(0.02, self.control_loop)  # 50 Hz

    def on_params_changed(self, params):
        for param in params:
            if param.name in ('goal_x', 'goal_y'):
                self.reached = False
                self.ang_pid.reset()
                self.last_time = None
            elif param.name == 'kp_ang':
                self.ang_pid.kp = param.value
            elif param.name == 'ki_ang':
                self.ang_pid.ki = param.value
            elif param.name == 'kd_ang':
                self.ang_pid.kd = param.value
            elif param.name == 'w_max':
                self.ang_pid.out_min = -param.value
                self.ang_pid.out_max = param.value
        return SetParametersResult(successful=True)

    def pose_callback(self, msg: Pose):
        self.pose = msg

    def control_loop(self):
        if self.pose is None or self.reached:
            return

        now = self.get_clock().now()
        if self.last_time is None:
            self.last_time = now
            return

        dt = (now - self.last_time).nanoseconds / 1e9
        self.last_time = now

        goal_x = self.get_parameter('goal_x').value
        goal_y = self.get_parameter('goal_y').value
        k_lin = self.get_parameter('k_lin').value
        v_max = self.get_parameter('v_max').value
        tol = self.get_parameter('tolerance').value

        dx = goal_x - self.pose.x
        dy = goal_y - self.pose.y
        dist_err = math.hypot(dx, dy)

        if dist_err < tol:
            self.cmd_pub.publish(Twist())
            self.reached = True
            self.ang_pid.reset()
            self.get_logger().info(
                f'Goal ({goal_x:.2f}, {goal_y:.2f}) reached '
                f'(final error: {dist_err:.3f})'
            )
            return

        desired_theta = math.atan2(dy, dx)
        heading_err = desired_theta - self.pose.theta
        heading_err = math.atan2(math.sin(heading_err), math.cos(heading_err))

        cmd = Twist()
        cmd.linear.x = min(k_lin * dist_err, v_max) * max(0.0, math.cos(heading_err))
        cmd.angular.z = self.ang_pid.update(heading_err, dt)
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GoToGoalNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
