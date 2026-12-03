"""Minimal ROS 2 publisher node template with parameter and timer."""

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64


class PublisherTemplate(Node):
    """Publish periodic messages with a runtime-configurable rate parameter."""

    def __init__(self):
        """Initialize node, parameter, QoS publisher, and timer."""
        # node name must match YAML key
        super().__init__('publisher_node')

        self.declare_parameter('publish_rate_hz', 2.0)
        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        if self.publish_rate_hz <= 0.0:
            self.publish_rate_hz = 2.0

        # Best-effort avoids queuing stalls when high-rate telemetry drops old samples.
        pub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.publisher_ = self.create_publisher(Float64, 'output_topic', pub_qos)
        self.counter = 0
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.timer_callback)
        self.add_on_set_parameters_callback(self.on_parameter_change)

    def on_parameter_change(self, params) -> SetParametersResult:
        """Reject non-positive rates and recreate timer when rate changes."""
        new_rate = self.publish_rate_hz
        for param in params:
            if param.name == 'publish_rate_hz':
                rate = float(param.value)
                if rate <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate_hz must be greater than 0.0',
                    )
                new_rate = rate

        if new_rate != self.publish_rate_hz:
            self.publish_rate_hz = new_rate
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.timer_callback)

        return SetParametersResult(successful=True)

    def timer_callback(self) -> None:
        """Publish a placeholder numeric sample on each timer tick."""
        msg = Float64()
        msg.data = float(self.counter)
        self.counter += 1
        self.publisher_.publish(msg)
        self.get_logger().info(f'Published: {msg.data:.2f}')


def main(args=None) -> None:
    """Entry point for the publisher node."""
    rclpy.init(args=args)
    node = PublisherTemplate()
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
