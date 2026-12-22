#!/usr/bin/env python3
"""Sequential Nav2 task runner that logs estimated vs. actual travel time."""

import math
import os
import time
import yaml

from ament_index_python.packages import get_package_share_directory
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


class SequentialTaskRunner(Node):
    def __init__(self) -> None:
        super().__init__('sequential_task_runner')

        default_yaml = os.path.join(
            get_package_share_directory('tb4_task_demo'), 'config', 'waypoints_lab.yaml'
        )
        self.declare_parameter('namespace', '/robot3')
        self.declare_parameter('nominal_speed', 0.20)
        self.declare_parameter('waypoints_file', default_yaml)
        self.declare_parameter('dry_run', False)

        ns = self.get_parameter('namespace').value.rstrip('/')
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        self.ns = ns
        self.nominal_speed = max(float(self.get_parameter('nominal_speed').value), 0.05)
        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.current_xy = None
        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, f'{self.ns}/amcl_pose', self._on_amcl_pose, amcl_qos
        )
        self._client = ActionClient(self, NavigateToPose, f'{self.ns}/navigate_to_pose')

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.current_xy = (p.x, p.y)

    def _load_waypoints(self) -> list:
        with open(self.waypoints_file, 'r', encoding='utf-8') as f:
            data = yaml.safe_load(f) or {}
        return data.get('waypoints', [])

    def _build_goal(self, wp: dict) -> NavigateToPose.Goal:
        yaw = math.radians(float(wp.get('yaw_deg', 0.0)))
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(wp['x'])
        goal.pose.pose.position.y = float(wp['y'])
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        return goal

    def run_sequence(self) -> None:
        waypoints = self._load_waypoints()
        if not waypoints:
            self.get_logger().error(f'No waypoints found in {self.waypoints_file}')
            return

        self.get_logger().info(
            f'Loaded {len(waypoints)} waypoints from {self.waypoints_file} '
            f'(ns={self.ns}, v_nom={self.nominal_speed:.2f} m/s, dry_run={self.dry_run})'
        )

        if self.dry_run:
            prev = (0.0, 0.0)
            for wp in waypoints:
                dist = math.hypot(wp['x'] - prev[0], wp['y'] - prev[1])
                t_est = dist / self.nominal_speed
                self.get_logger().info(
                    f"[DRY-RUN] -> {wp['name']} ({wp['x']:.2f}, {wp['y']:.2f}, {wp['yaw_deg']} deg) | "
                    f"d={dist:.2f} m, t_est={t_est:.1f} s"
                )
                prev = (wp['x'], wp['y'])
            return

        # Cho amcl_pose 2 giay de lay vi tri xuat phat thuc te (neu co)
        t_wait = time.monotonic()
        while self.current_xy is None and (time.monotonic() - t_wait) < 2.0:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'Action server {self.ns}/navigate_to_pose unavailable.')
            return

        prev_xy = self.current_xy or (0.0, 0.0)
        summary = []

        for wp in waypoints:
            start_xy = self.current_xy or prev_xy
            dist = math.hypot(wp['x'] - start_xy[0], wp['y'] - start_xy[1])
            t_est = dist / self.nominal_speed
            self.get_logger().info(
                f"Dispatching {wp['name']} ({wp['x']:.2f}, {wp['y']:.2f}) | d={dist:.2f} m, t_est={t_est:.1f} s"
            )

            t0 = time.monotonic()
            send_fut = self._client.send_goal_async(
                self._build_goal(wp),
                feedback_callback=lambda fb, name=wp['name']: self.get_logger().info(
                    f"[{name}] remaining={fb.feedback.distance_remaining:.2f} m",
                    throttle_duration_sec=1.5,
                ),
            )
            rclpy.spin_until_future_complete(self, send_fut)
            handle = send_fut.result()
            if handle is None or not handle.accepted:
                self.get_logger().error(f"Goal {wp['name']} rejected. Stopping sequence.")
                break

            res_fut = handle.get_result_async()
            rclpy.spin_until_future_complete(self, res_fut)
            t_actual = time.monotonic() - t0
            status = res_fut.result().status
            ok = status == GoalStatus.STATUS_SUCCEEDED
            summary.append((wp['name'], dist, t_est, t_actual, ok))
            prev_xy = (wp['x'], wp['y'])
            if not ok:
                self.get_logger().warn(f"Goal {wp['name']} failed (status={status}). Stopping.")
                break

        self.get_logger().info('=== TASK TIMING SUMMARY ===')
        for name, d, te, ta, ok in summary:
            self.get_logger().info(
                f"  {name}: {'OK' if ok else 'FAIL'} | d={d:.2f} m | t_est={te:.1f} s | "
                f"t_actual={ta:.1f} s | delta={ta - te:+.1f} s"
            )


def main() -> None:
    rclpy.init()
    node = SequentialTaskRunner()
    try:
        node.run_sequence()
    except KeyboardInterrupt:
        node.get_logger().warn('Interrupted by user.')
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
