"""Minimal ROS 2 subscriber node template with explicit QoS."""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float64


class SubscriberTemplate(Node):
    """Subscribe to a topic using an explicit QoS profile."""

    def __init__(self):
        """Initialize node, QoS profile, and topic subscription."""
        # node name must match YAML key
        super().__init__('subscriber_node')

        # Best-effort matches sensor/stream publishers and prevents DDS QoS mismatch drops.
        sub_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.subscription = self.create_subscription(
            Float64,
            'input_topic',
            self.listener_callback,
            sub_qos,
        )

    def listener_callback(self, msg: Float64) -> None:
        """Handle incoming messages."""
        self.get_logger().info(f'Received: {msg.data:.2f}')


def main(args=None) -> None:
    """Entry point for the subscriber node."""
    rclpy.init(args=args)
    node = SubscriberTemplate()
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
