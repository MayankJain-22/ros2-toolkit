"""Countdown ROS 2 action client that sends a goal and cancels it mid-run."""

import time

from action_msgs.msg import GoalStatus
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from tk_interfaces.action import Countdown


class CountdownClient(Node):
    """Action client for sending goals to /p1/countdown and logging feedback."""

    def __init__(self):
        """Initialize the action client node."""
        super().__init__('countdown_client')
        self._client = ActionClient(self, Countdown, '/p1/countdown')
        self._send_goal_future = None

    def send_goal(self, start: int = 10):
        """Wait for the server and asynchronously dispatch a countdown goal."""
        if not self._client.wait_for_server(timeout_sec=5.0):
            raise RuntimeError('Countdown action server not available.')
        goal = Countdown.Goal()
        goal.start = int(start)
        self.get_logger().info(f'Sending countdown goal with start={goal.start}')
        self._send_goal_future = self._client.send_goal_async(
            goal,
            feedback_callback=self.feedback_callback,
        )
        return self._send_goal_future

    def feedback_callback(self, feedback_msg) -> None:
        """Log the remaining count from incoming action feedback."""
        remaining = feedback_msg.feedback.remaining
        self.get_logger().info(f'Feedback received - remaining: {remaining}')


def run_countdown_and_cancel(
    node: CountdownClient,
    start: int = 10,
    cancel_after_sec: float = 3.0,
) -> None:
    """Send a countdown goal, spin for a few seconds, then cancel and fetch the result."""
    send_goal_future = node.send_goal(start=start)
    rclpy.spin_until_future_complete(node, send_goal_future)

    goal_handle = send_goal_future.result()
    if goal_handle is None or not goal_handle.accepted:
        node.get_logger().error('Goal was rejected by the action server.')
        return

    node.get_logger().info('Goal accepted. Spinning for ~3 seconds to receive feedback...')
    deadline = time.monotonic() + cancel_after_sec
    while time.monotonic() < deadline and rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0.1)

    node.get_logger().info('Requesting goal cancellation...')
    cancel_future = goal_handle.cancel_goal_async()
    rclpy.spin_until_future_complete(node, cancel_future)
    cancel_response = cancel_future.result()

    is_canceling = False
    if cancel_response is not None:
        is_canceling = any(
            g.goal_id == goal_handle.goal_id for g in cancel_response.goals_canceling
        )
    node.get_logger().info(f'Goal in goals_canceling: {is_canceling}')
    if not is_canceling:
        node.get_logger().warn('Cancellation was not accepted by the server.')

    result_future = goal_handle.get_result_async()
    rclpy.spin_until_future_complete(node, result_future)
    wrapped_result = result_future.result()

    if wrapped_result is not None:
        status = wrapped_result.status
        result = wrapped_result.result
        node.get_logger().info(
            f'Final status: {status} | '
            f'completed={result.completed}, final_value={result.final_value}'
        )
        print(f'Status: {status} (CANCELED={GoalStatus.STATUS_CANCELED})')
        print(f'Result: completed={result.completed}, final_value={result.final_value}')


def main(args=None) -> None:
    """Entry point for the countdown_client node."""
    rclpy.init(args=args)
    node = CountdownClient()
    try:
        run_countdown_and_cancel(node, start=10, cancel_after_sec=3.0)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
