import rclpy
from rclpy.node import Node


class HelloNode(Node):

    def __init__(self):
        super().__init__('hello_node')

        # Declare a parameter with a default value
        self.declare_parameter('who', 'World')

        # Create a timer that runs every 1 second
        self.timer = self.create_timer(1.0, self.timer_callback)

    def timer_callback(self):

        # Read the parameter value
        who = self.get_parameter('who').value

        # Print the greeting
        self.get_logger().info(f'Hello {who}!')


def main(args=None):

    rclpy.init(args=args)

    node = HelloNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
