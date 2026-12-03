"""Temperature monitor node that computes rolling averages and publishes alarms."""

import math

from node_zoo.stats import RollingMean
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, Float32
from std_srvs.srv import Trigger


class MonitorNode(Node):
    """Subscribe to temperature readings, publish rolling mean and alarm status."""

    def __init__(self):
        """Initialize parameters, subscription, publishers, callback, and service."""
        # node name must match YAML key
        super().__init__('monitor')

        self.declare_parameter('window_size', 5)
        self.declare_parameter('alarm_threshold', 30.0)

        window_size = int(self.get_parameter('window_size').value)
        if window_size <= 0:
            self.get_logger().warn('window_size must be positive; defaulting to 5')
            window_size = 5

        self.alarm_threshold = float(self.get_parameter('alarm_threshold').value)
        if not math.isfinite(self.alarm_threshold):
            self.get_logger().warn('alarm_threshold must be finite; defaulting to 30.0')
            self.alarm_threshold = 30.0

        self.rolling_mean = RollingMean(window_size)

        # Best-effort matches sensor_sim publisher QoS to avoid DDS incompatibility drops.
        monitor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.subscription = self.create_subscription(
            Float32,
            'temperature',
            self.temperature_callback,
            monitor_qos,
        )
        self.avg_publisher = self.create_publisher(Float32, 'temperature_avg', 10)
        self.alarm_publisher = self.create_publisher(Bool, 'alarm', 10)

        # Relative name resolves to /<ns>/reset_stats (e.g., /p1/reset_stats).
        self.reset_service = self.create_service(
            Trigger,
            'reset_stats',
            self.reset_stats_callback,
        )

        self.add_on_set_parameters_callback(self.on_parameter_change)

    def on_parameter_change(self, params) -> SetParametersResult:
        """Apply live parameter changes to alarm_threshold after validation."""
        new_threshold = self.alarm_threshold
        for param in params:
            if param.name == 'alarm_threshold':
                val = float(param.value)
                if not math.isfinite(val):
                    return SetParametersResult(
                        successful=False,
                        reason='alarm_threshold must be a finite number',
                    )
                new_threshold = val

        if not math.isclose(new_threshold, self.alarm_threshold):
            self.alarm_threshold = new_threshold
            self.get_logger().info(f'Updated alarm_threshold to {self.alarm_threshold:.2f} C')

        return SetParametersResult(successful=True)

    def temperature_callback(self, msg: Float32) -> None:
        """Update rolling mean, publish average and alarm flag, and log status."""
        self.rolling_mean.add(float(msg.data))
        avg = self.rolling_mean.mean()
        is_alarm = avg > self.alarm_threshold

        avg_msg = Float32()
        avg_msg.data = float(avg)
        self.avg_publisher.publish(avg_msg)

        alarm_msg = Bool()
        alarm_msg.data = bool(is_alarm)
        self.alarm_publisher.publish(alarm_msg)

        sample_count = len(self.rolling_mean.values)
        self.get_logger().info(
            f'Temp: {msg.data:.2f} C | Avg (n={sample_count}): {avg:.2f} C'
        )
        if is_alarm:
            self.get_logger().warn(
                f'Alarm: rolling mean {avg:.2f} C > {self.alarm_threshold:.2f} C'
            )

    def reset_stats_callback(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Clear stored readings and report how many samples were removed."""
        del request
        cleared_count = len(self.rolling_mean.values)
        self.rolling_mean.reset()
        self.get_logger().info(f'Reset rolling mean ({cleared_count} samples cleared).')
        response.success = True
        response.message = f'Rolling mean reset; cleared {cleared_count} samples.'
        return response


def main(args=None) -> None:
    """Entry point for the monitor node."""
    rclpy.init(args=args)
    node = MonitorNode()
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
