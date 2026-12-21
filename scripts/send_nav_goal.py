#!/usr/bin/env python3
"""Minimal ROS 2 Action Client to send a Nav2 goal to a namespaced TurtleBot 4.

This is the core interface that a multi-robot task allocation module will call
to dispatch goals to individual robots (/robot1 .. /robot5).

Example:
    python3 send_nav_goal.py --ns /robot3 --x 1.0 --y 0.5 --yaw-deg 0
"""

import argparse
import math
import sys

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


class Nav2GoalSender(Node):
    def __init__(self, namespace: str) -> None:
        super().__init__('nav2_goal_sender')
        ns = namespace.rstrip('/')
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        self.action_name = f'{ns}/navigate_to_pose'
        self._client = ActionClient(self, NavigateToPose, self.action_name)

    def send_goal(self, x: float, y: float, yaw_rad: float, timeout_sec: float = 10.0) -> int:
        self.get_logger().info(f'Waiting for action server: {self.action_name} ...')
        if not self._client.wait_for_server(timeout_sec=timeout_sec):
            self.get_logger().error(
                f'Action server {self.action_name} not available after {timeout_sec}s. '
                'Is nav2_robot.launch.py running and active?'
            )
            return 1

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.position.z = 0.0
        # 2D yaw (rad) -> quaternion (0, 0, sin(yaw/2), cos(yaw/2))
        goal_msg.pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        goal_msg.pose.pose.orientation.w = math.cos(yaw_rad / 2.0)

        self.get_logger().info(
            f'Sending goal to {self.action_name}: x={x:.2f} m, y={y:.2f} m, '
            f'yaw={math.degrees(yaw_rad):.1f} deg'
        )
        send_future = self._client.send_goal_async(
            goal_msg, feedback_callback=self._on_feedback
        )
        rclpy.spin_until_future_complete(self, send_future)
        goal_handle = send_future.result()

        if goal_handle is None or not goal_handle.accepted:
            self.get_logger().error('Goal rejected by Nav2.')
            return 2

        self.get_logger().info('Goal accepted. Navigating... (Press Ctrl+C to cancel)')
        result_future = goal_handle.get_result_async()
        try:
            rclpy.spin_until_future_complete(self, result_future)
        except KeyboardInterrupt:
            self.get_logger().warn('Ctrl+C received — cancelling goal...')
            cancel_future = goal_handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self, cancel_future, timeout_sec=3.0)
            return 130

        result = result_future.result()
        status = result.status if result is not None else GoalStatus.STATUS_UNKNOWN
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.get_logger().info('Navigation SUCCEEDED.')
            return 0
        self.get_logger().warn(f'Navigation ended with status code: {status}')
        return 3

    def _on_feedback(self, feedback_msg) -> None:
        fb = feedback_msg.feedback
        self.get_logger().info(
            f'Distance remaining: {fb.distance_remaining:.2f} m | '
            f'Recoveries: {fb.number_of_recoveries}',
            throttle_duration_sec=1.0,
        )


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description='Send a single Nav2 goal to a TurtleBot 4.')
    parser.add_argument('--ns', default='/robot3', help='Robot namespace (default: /robot3)')
    parser.add_argument('--x', type=float, required=True, help='Target X in map frame (meters)')
    parser.add_argument('--y', type=float, required=True, help='Target Y in map frame (meters)')
    parser.add_argument(
        '--yaw-deg', type=float, default=0.0, help='Target heading in degrees (default: 0.0)'
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    rclpy.init()
    node = Nav2GoalSender(args.ns)
    try:
        return node.send_goal(args.x, args.y, math.radians(args.yaw_deg))
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    sys.exit(main())
