"""Simulated temperature sensor ROS 2 publisher node."""

import math
import random

from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import Float32


class SensorSim(Node):
    """Publish a deterministic sinusoidal temperature with configurable Gaussian noise."""

    def __init__(self):
        """Initialize parameters, publisher, parameter callback, and periodic timer."""
        super().__init__('sensor_sim')

        self.declare_parameter('publish_rate_hz', 2.0)
        self.declare_parameter('base_temp', 25.0)
        self.declare_parameter('noise_std', 0.2)

        self.publish_rate_hz = float(self.get_parameter('publish_rate_hz').value)
        self.base_temp = float(self.get_parameter('base_temp').value)
        self.noise_std = float(self.get_parameter('noise_std').value)

        if self.publish_rate_hz <= 0.0:
            self.get_logger().warn('publish_rate_hz must be positive; defaulting to 2.0 Hz')
            self.publish_rate_hz = 2.0
        if self.noise_std < 0.0:
            self.get_logger().warn('noise_std cannot be negative; defaulting to 0.0')
            self.noise_std = 0.0

        sensor_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
        )
        self.publisher_ = self.create_publisher(Float32, 'temperature', sensor_qos)
        self.start_time = self.get_clock().now()
        self.timer = self.create_timer(1.0 / self.publish_rate_hz, self.publish_temperature)

        self.add_on_set_parameters_callback(self.on_parameter_change)

    def on_parameter_change(self, params) -> SetParametersResult:
        """Validate runtime parameter updates and adjust timer period dynamically."""
        new_rate = self.publish_rate_hz
        new_base = self.base_temp
        new_noise = self.noise_std

        for param in params:
            if param.name == 'publish_rate_hz':
                val = float(param.value)
                if val <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate_hz must be greater than 0.0',
                    )
                new_rate = val
            elif param.name == 'base_temp':
                new_base = float(param.value)
            elif param.name == 'noise_std':
                val = float(param.value)
                if val < 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='noise_std must be >= 0.0',
                    )
                new_noise = val

        rate_changed = not math.isclose(new_rate, self.publish_rate_hz)
        self.publish_rate_hz = new_rate
        self.base_temp = new_base
        self.noise_std = new_noise

        if rate_changed:
            self.timer.cancel()
            self.destroy_timer(self.timer)
            self.timer = self.create_timer(
                1.0 / self.publish_rate_hz,
                self.publish_temperature,
            )
            self.get_logger().info(f'Updated publish_rate_hz to {self.publish_rate_hz:.2f} Hz')

        return SetParametersResult(successful=True)

    def publish_temperature(self) -> None:
        """Compute and publish one simulated temperature sample."""
        elapsed_sec = (self.get_clock().now() - self.start_time).nanoseconds / 1e9
        signal = self.base_temp + 5.0 * math.sin(2.0 * math.pi * 0.1 * elapsed_sec)
        noise = random.gauss(0.0, self.noise_std) if self.noise_std > 0.0 else 0.0

        msg = Float32()
        msg.data = float(signal + noise)
        self.publisher_.publish(msg)
        self.get_logger().info(f'Published temperature: {msg.data:.2f} C')


def main(args=None) -> None:
    """Entry point for the sensor_sim node."""
    rclpy.init(args=args)
    node = SensorSim()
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
