"""Minimal ROS 2 Trigger service server template."""

import rclpy
from rclpy.node import Node
from std_srvs.srv import Trigger


class ServiceServerTemplate(Node):
    """Expose a std_srvs/srv/Trigger service endpoint."""

    def __init__(self):
        """Initialize node and service callback."""
        # node name must match YAML key
        super().__init__('service_server')

        # Relative name resolves under the node's namespace; use '~/...' for node-private scope.
        self.srv = self.create_service(
            Trigger,
            'trigger_action',
            self.handle_service_request,
        )

    def handle_service_request(
        self,
        request: Trigger.Request,
        response: Trigger.Response,
    ) -> Trigger.Response:
        """Process service call and populate response fields."""
        del request
        response.success = True
        response.message = 'Action completed.'
        self.get_logger().info(response.message)
        return response


def main(args=None) -> None:
    """Entry point for the service server node."""
    rclpy.init(args=args)
    node = ServiceServerTemplate()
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
