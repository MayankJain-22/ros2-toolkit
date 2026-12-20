from geometry_msgs.msg import Twist
import rclpy
from rclpy.node import Node


def slew(current: float, target: float, tau: float, rate_max: float, dt: float) -> float:
    """Move current toward target with a first-order lag and a rate limit."""
    step = (target - current) * dt / tau if tau > 0.0 else (target - current)
    limit = rate_max * dt
    step = max(-limit, min(step, limit))
    return current + step


class PlantLag(Node):
    """Adds actuator lag, acceleration limits, and a command watchdog."""

    def __init__(self):
        super().__init__('plant_lag')
        self.declare_parameter('tau', 0.3)
        self.declare_parameter('a_max', 4.0)
        self.declare_parameter('alpha_max', 8.0)
        self.declare_parameter('watchdog_timeout', 0.5)

        self.dt = 0.02
        self.target = Twist()
        self.current = Twist()
        self.last_raw_time = None

        self.create_subscription(Twist, '/cmd_vel_raw', self.on_raw, 10)
        self.pub = self.create_publisher(Twist, '/turtle1/cmd_vel', 10)
        self.create_timer(self.dt, self.step)

    def on_raw(self, msg: Twist):
        self.target = msg
        self.last_raw_time = self.get_clock().now()

    def step(self):
        timeout = self.get_parameter('watchdog_timeout').value
        if self.last_raw_time is not None:
            elapsed = (self.get_clock().now() - self.last_raw_time).nanoseconds / 1e9
            if elapsed > timeout:
                self.target = Twist()

        tau = self.get_parameter('tau').value
        a_max = self.get_parameter('a_max').value
        alpha_max = self.get_parameter('alpha_max').value

        self.current.linear.x = slew(
            self.current.linear.x, self.target.linear.x, tau, a_max, self.dt
        )
        self.current.angular.z = slew(
            self.current.angular.z, self.target.angular.z, tau, alpha_max, self.dt
        )
        self.pub.publish(self.current)


def main(args=None):
    rclpy.init(args=args)
    node = PlantLag()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
