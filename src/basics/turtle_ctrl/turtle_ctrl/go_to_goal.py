from geometry_msgs.msg import Twist
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node

from turtle_ctrl.goto_controller import GoToController

from turtlesim.msg import Pose


class GoToGoalNode(Node):
    """Thin ROS 2 wrapper around GoToController."""

    def __init__(self):
        super().__init__('go_to_goal')

        self.declare_parameter('goal_x', 8.0)
        self.declare_parameter('goal_y', 8.0)
        self.declare_parameter('k_lin', 1.5)
        self.declare_parameter('kp_ang', 6.0)
        self.declare_parameter('ki_ang', 0.0)
        self.declare_parameter('kd_ang', 1.0)
        self.declare_parameter('v_max', 2.0)
        self.declare_parameter('w_max', 4.0)
        self.declare_parameter('tolerance', 0.1)

        self.ctrl = GoToController(
            k_lin=self.get_parameter('k_lin').value,
            v_max=self.get_parameter('v_max').value,
            w_max=self.get_parameter('w_max').value,
            kp_ang=self.get_parameter('kp_ang').value,
            ki_ang=self.get_parameter('ki_ang').value,
            kd_ang=self.get_parameter('kd_ang').value,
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
                self.ctrl.reset()
                self.last_time = None
            elif param.name == 'k_lin':
                self.ctrl.k_lin = param.value
            elif param.name == 'v_max':
                self.ctrl.v_max = param.value
            elif param.name == 'kp_ang':
                self.ctrl.ang_pid.kp = param.value
            elif param.name == 'ki_ang':
                self.ctrl.ang_pid.ki = param.value
            elif param.name == 'kd_ang':
                self.ctrl.ang_pid.kd = param.value
            elif param.name == 'w_max':
                self.ctrl.w_max = param.value
                self.ctrl.ang_pid.out_min = -param.value
                self.ctrl.ang_pid.out_max = param.value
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
        tol = self.get_parameter('tolerance').value

        v, w, dist_err = self.ctrl.compute(
            self.pose.x, self.pose.y, self.pose.theta, goal_x, goal_y, dt
        )

        if dist_err < tol:
            self.cmd_pub.publish(Twist())
            self.reached = True
            self.ctrl.reset()
            self.get_logger().info(
                f'Goal ({goal_x:.2f}, {goal_y:.2f}) reached '
                f'(final error: {dist_err:.3f})'
            )
            return

        cmd = Twist()
        cmd.linear.x = v
        cmd.angular.z = w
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
