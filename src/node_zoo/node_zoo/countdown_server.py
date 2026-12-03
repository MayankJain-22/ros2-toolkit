"""Countdown ROS 2 action server implementation."""

import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tk_interfaces.action import Countdown


class CountdownServer(Node):
    """Action server that counts down from start to zero with cancellation support."""

    def __init__(self):
        """Initialize the countdown action server and callback group."""
        super().__init__('countdown_server')
        self._callback_group = ReentrantCallbackGroup()
        self._action_server = ActionServer(
            self,
            Countdown,
            'countdown',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=self._callback_group,
        )

    def goal_callback(self, goal_request: Countdown.Goal) -> GoalResponse:
        """Accept non-negative countdown start values and reject negative ones."""
        if goal_request.start < 0:
            self.get_logger().warn(f'Rejecting negative start value: {goal_request.start}')
            return GoalResponse.REJECT
        self.get_logger().info(f'Accepted countdown goal from {goal_request.start}')
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle) -> CancelResponse:
        """Accept incoming goal cancellation requests."""
        del goal_handle
        self.get_logger().info('Received cancel request for countdown goal')
        return CancelResponse.ACCEPT

    def execute_callback(self, goal_handle) -> Countdown.Result:
        """Run the countdown loop, publishing feedback and checking for cancellation."""
        remaining = int(goal_handle.request.start)
        feedback_msg = Countdown.Feedback()
        result = Countdown.Result()

        while remaining >= 0:
            if goal_handle.is_cancel_requested:
                goal_handle.canceled()
                self.get_logger().info(f'Countdown canceled at remaining={remaining}')
                result.completed = False
                result.final_value = int(remaining)
                return result

            feedback_msg.remaining = int(remaining)
            goal_handle.publish_feedback(feedback_msg)
            self.get_logger().info(f'Countdown remaining: {remaining}')

            if remaining == 0:
                break

            time.sleep(1.0)
            remaining -= 1

        goal_handle.succeed()
        self.get_logger().info('Countdown completed successfully')
        result.completed = True
        result.final_value = 0
        return result


def main(args=None) -> None:
    """Entry point for the countdown_server node."""
    rclpy.init(args=args)
    node = CountdownServer()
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
