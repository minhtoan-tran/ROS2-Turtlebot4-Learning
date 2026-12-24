#!/usr/bin/env python3
"""Sequential Nav2 task runner logging motion & communication uncertainty to CSV."""

import csv
from datetime import datetime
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
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import BatteryState, LaserScan


class SequentialTaskRunner(Node):
    def __init__(self) -> None:
        super().__init__('sequential_task_runner')

        default_yaml = os.path.join(
            get_package_share_directory('tb4_task_demo'), 'config', 'waypoints_lab.yaml'
        )
        default_log_dir = os.path.expanduser('~/New_Era/ROS2-Learning/logs')

        self.declare_parameter('namespace', '/robot3')
        self.declare_parameter('nominal_speed', 0.20)
        self.declare_parameter('waypoints_file', default_yaml)
        self.declare_parameter('scenario', 'static')
        self.declare_parameter('log_dir', default_log_dir)
        self.declare_parameter('dry_run', False)

        ns = self.get_parameter('namespace').value.rstrip('/')
        if ns and not ns.startswith('/'):
            ns = '/' + ns
        self.ns = ns
        self.nominal_speed = max(float(self.get_parameter('nominal_speed').value), 0.05)
        self.waypoints_file = self.get_parameter('waypoints_file').value
        self.scenario = str(self.get_parameter('scenario').value)
        self.log_dir = str(self.get_parameter('log_dir').value)
        self.dry_run = bool(self.get_parameter('dry_run').value)

        self.current_xy = None
        self.battery_pct = None
        self._latencies_ms: list[float] = []

        amcl_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.create_subscription(
            PoseWithCovarianceStamped, f'{self.ns}/amcl_pose', self._on_amcl_pose, amcl_qos
        )
        self.create_subscription(
            LaserScan, f'{self.ns}/scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            BatteryState, f'{self.ns}/battery_state', self._on_battery, qos_profile_sensor_data
        )
        self._client = ActionClient(self, NavigateToPose, f'{self.ns}/navigate_to_pose')

    def _on_amcl_pose(self, msg: PoseWithCovarianceStamped) -> None:
        p = msg.pose.pose.position
        self.current_xy = (p.x, p.y)

    def _on_scan(self, msg: LaserScan) -> None:
        stamp_sec = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp_sec > 0.0:
            self._latencies_ms.append((time.time() - stamp_sec) * 1000.0)

    def _on_battery(self, msg: BatteryState) -> None:
        self.battery_pct = round(msg.percentage * 100.0, 1)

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

    def _write_csv(self, rows: list[dict]) -> str:
        os.makedirs(self.log_dir, exist_ok=True)
        ns_tag = self.ns.lstrip('/') or 'robot'
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        path = os.path.join(self.log_dir, f'{ns_tag}_{self.scenario}_{ts}.csv')
        fieldnames = [
            'timestamp', 'robot_ns', 'scenario', 'waypoint', 'status',
            'd_euclidean_m', 'd_path_m', 'v_nom_mps', 't_est_s', 't_actual_s',
            'delta_t_s', 'v_eff_mps', 'scan_latency_mean_ms', 'scan_latency_max_ms',
            'battery_start_pct', 'battery_end_pct',
        ]
        with open(path, 'w', newline='', encoding='utf-8') as f:
            writer = csv.DictWriter(f, fieldnames=fieldnames)
            writer.writeheader()
            writer.writerows(rows)
        return path

    def run_sequence(self) -> None:
        waypoints = self._load_waypoints()
        if not waypoints:
            self.get_logger().error(f'No waypoints found in {self.waypoints_file}')
            return

        self.get_logger().info(
            f'Loaded {len(waypoints)} waypoints from {self.waypoints_file} '
            f'(ns={self.ns}, scenario={self.scenario}, v_nom={self.nominal_speed:.2f} m/s, dry_run={self.dry_run})'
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

        t_wait = time.monotonic()
        while self.current_xy is None and (time.monotonic() - t_wait) < 2.0:
            rclpy.spin_once(self, timeout_sec=0.1)

        if not self._client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'Action server {self.ns}/navigate_to_pose unavailable.')
            return

        prev_xy = self.current_xy or (0.0, 0.0)
        rows: list[dict] = []

        for wp in waypoints:
            start_xy = self.current_xy or prev_xy
            d_euclid = math.hypot(wp['x'] - start_xy[0], wp['y'] - start_xy[1])
            t_est = d_euclid / self.nominal_speed
            self._latencies_ms.clear()
            bat_start = self.battery_pct
            d_path = {'val': None}

            self.get_logger().info(
                f"Dispatching {wp['name']} ({wp['x']:.2f}, {wp['y']:.2f}) | "
                f"d={d_euclid:.2f} m, t_est={t_est:.1f} s"
            )

            def _on_fb(fb_msg, name=wp['name'], dp=d_path):
                rem = float(fb_msg.feedback.distance_remaining)
                if dp['val'] is None and rem > 0.05:
                    dp['val'] = rem
                self.get_logger().info(
                    f'[{name}] remaining={rem:.2f} m', throttle_duration_sec=1.5
                )

            t0 = time.monotonic()
            send_fut = self._client.send_goal_async(self._build_goal(wp), feedback_callback=_on_fb)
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

            d_path_val = d_path['val'] if d_path['val'] is not None else d_euclid
            v_eff = d_path_val / t_actual if t_actual > 0.0 else 0.0
            lat_mean = sum(self._latencies_ms) / len(self._latencies_ms) if self._latencies_ms else 0.0
            lat_max = max(self._latencies_ms) if self._latencies_ms else 0.0

            rows.append({
                'timestamp': datetime.now().isoformat(timespec='seconds'),
                'robot_ns': self.ns,
                'scenario': self.scenario,
                'waypoint': wp['name'],
                'status': 'OK' if ok else f'FAIL({status})',
                'd_euclidean_m': round(d_euclid, 3),
                'd_path_m': round(d_path_val, 3),
                'v_nom_mps': round(self.nominal_speed, 3),
                't_est_s': round(t_est, 2),
                't_actual_s': round(t_actual, 2),
                'delta_t_s': round(t_actual - t_est, 2),
                'v_eff_mps': round(v_eff, 3),
                'scan_latency_mean_ms': round(lat_mean, 1),
                'scan_latency_max_ms': round(lat_max, 1),
                'battery_start_pct': bat_start if bat_start is not None else '',
                'battery_end_pct': self.battery_pct if self.battery_pct is not None else '',
            })
            prev_xy = (wp['x'], wp['y'])
            if not ok:
                self.get_logger().warn(f"Goal {wp['name']} failed (status={status}). Stopping.")
                break

        self.get_logger().info('=== TASK TIMING & LATENCY SUMMARY ===')
        for r in rows:
            self.get_logger().info(
                f"  {r['waypoint']}: {r['status']} | d={r['d_euclidean_m']:.2f}m (path={r['d_path_m']:.2f}m) | "
                f"t_est={r['t_est_s']:.1f}s | t_actual={r['t_actual_s']:.1f}s (delta={r['delta_t_s']:+.1f}s) | "
                f"v_eff={r['v_eff_mps']:.3f}m/s | scan_lat={r['scan_latency_mean_ms']:.1f}/{r['scan_latency_max_ms']:.1f}ms"
            )
        if rows:
            csv_path = self._write_csv(rows)
            self.get_logger().info(f'CSV log saved to: {csv_path}')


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
