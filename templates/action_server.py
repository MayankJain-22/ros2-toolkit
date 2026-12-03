"""Minimal ROS 2 action server template with goal, cancel, and execute callbacks."""

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

# Replace with your package's generated action type, e.g.:
# from your_interfaces.action import YourAction as ActionType


class ActionServerTemplate(Node):
    """Skeleton action server handling goal acceptance, cancellation, and execution."""

    def __init__(self, action_type, action_name: str = 'run_action'):
        """Initialize action server with a reentrant callback group."""
        # node name must match YAML key
        super().__init__('action_server')

        # Reentrant group lets cancel requests run concurrently while execute_callback loops.
        self._callback_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            action_type,
            action_name,
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._callback_group,
        )

    def goal_callback(self, goal_request) -> GoalResponse:
        """Decide whether to accept or reject incoming goals."""
        del goal_request
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        """Decide whether to accept incoming cancellation requests."""
        del goal_handle
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle):
        """Execute goal work, publish feedback, check cancellation, and return result."""
        feedback_msg = self._action_server._action_type.Feedback()
        result_msg = self._action_server._action_type.Result()

        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return result_msg

        goal_handle.publish_feedback(feedback_msg)
        goal_handle.succeed()
        return result_msg


def main(args=None, action_type=None) -> None:
    """Entry point using MultiThreadedExecutor for concurrent action/cancel handling."""
    rclpy.init(args=args)
    if action_type is None:
        raise ValueError('Pass a generated ROS 2 action class as action_type.')
    node = ActionServerTemplate(action_type=action_type)
    # MultiThreadedExecutor prevents blocking cancel callbacks during long-running execution.
    executor = MultiThreadedExecutor()
    executor.add_node(node)
    try:
        executor.spin()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
