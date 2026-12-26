#!/usr/bin/env python3
"""
Gui quy dao luoi 1 chieu (nav_msgs/Path noi suy day 0.15m) truc tiep toi Action
/<ns>/follow_path cua controller_server de robot bam chat lan duong & re goc 90 do
(thay vi de planner_server cua NavigateToPose tu ve duong tu do).

Dong thoi do sai so bam lan (cross-track error) & ghi log CSV phuc vu KLTN.
"""
import argparse
import csv
import math
import os
import time
from datetime import datetime

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import LaserScan


# 3 vong chu nhat 1 chieu tach thanh 4 CANH THANG DOC LAP (edge-by-edge)
# -> Triet tieu hoan toan hien tuong MPPI cat cheo goc 90 do va tranh tuong phai cho /robot3
PRESETS = {
    'r1': [
        [(-11.8, -15.8), (-11.8, -19.6)],
        [(-11.8, -19.6), (-11.1, -19.6)],
        [(-11.1, -19.6), (-11.1, -15.8)],
        [(-11.1, -15.8), (-11.8, -15.8)],
    ],
    'r2': [
        [(-10.4, -15.8), (-10.4, -19.6)],
        [(-10.4, -19.6), (-9.8, -19.6)],
        [(-9.8, -19.6), (-9.8, -15.8)],
        [(-9.8, -15.8), (-10.4, -15.8)],
    ],
    'r3': [
        [(-9.2, -15.8), (-9.2, -19.6)],
        [(-9.2, -19.6), (-8.6, -19.6)],
        [(-8.6, -19.6), (-8.6, -15.8)],
        [(-8.6, -15.8), (-9.2, -15.8)],
    ],
}


def densify_polyline(points, step=0.15):
    """Noi suy polyline thanh danh sach (x, y, yaw) cach deu ~step (m)."""
    dense = []
    for i in range(len(points) - 1):
        x0, y0 = points[i]
        x1, y1 = points[i + 1]
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        if dist < 1e-4:
            continue
        yaw = math.atan2(dy, dx)
        n = max(1, int(math.ceil(dist / step)))
        for k in range(n):
            t = k / float(n)
            dense.append((x0 + t * dx, y0 + t * dy, yaw))
    if points:
        x_end, y_end = points[-1]
        yaw_end = dense[-1][2] if dense else 0.0
        dense.append((x_end, y_end, yaw_end))
    return dense


def point_to_segment_dist(px, py, ax, ay, bx, by):
    abx, aby = bx - ax, by - ay
    ab2 = abx * abx + aby * aby
    if ab2 < 1e-9:
        return math.hypot(px - ax, py - ay)
    t = max(0.0, min(1.0, ((px - ax) * abx + (py - ay) * aby) / ab2))
    return math.hypot(px - (ax + t * abx), py - (ay + t * aby))


def polyline_length(points):
    return sum(math.hypot(points[i+1][0]-points[i][0], points[i+1][1]-points[i][1]) for i in range(len(points)-1))


class GridPathFollower(Node):
    def __init__(self, ns: str):
        super().__init__('grid_path_follower')
        self.ns = ns.rstrip('/')
        self.client = ActionClient(self, FollowPath, f'{self.ns}/follow_path')

        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.current_xy = None
        self.cte_samples = []
        self.active_polyline = None
        self.scan_latencies = []

        self.create_subscription(PoseWithCovarianceStamped, f'{self.ns}/amcl_pose', self._on_amcl, amcl_qos)
        self.create_subscription(LaserScan, f'{self.ns}/scan', self._on_scan, qos_profile_sensor_data)

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        x = msg.pose.pose.position.x
        y = msg.pose.pose.position.y
        self.current_xy = (x, y)
        if self.active_polyline and len(self.active_polyline) >= 2:
            d_min = min(
                point_to_segment_dist(x, y, self.active_polyline[i][0], self.active_polyline[i][1],
                                      self.active_polyline[i+1][0], self.active_polyline[i+1][1])
                for i in range(len(self.active_polyline) - 1)
            )
            self.cte_samples.append(d_min)

    def _on_scan(self, msg: LaserScan):
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:
            self.scan_latencies.append((now - stamp) * 1000.0)

    def wait_for_pose(self, timeout=3.0):
        t0 = time.time()
        while self.current_xy is None and (time.time() - t0) < timeout:
            rclpy.spin_once(self, timeout_sec=0.1)
        return self.current_xy

    def follow_polyline(self, waypoints, step=0.15):
        if not self.client.wait_for_server(timeout_sec=10.0):
            self.get_logger().error(f'Action server {self.ns}/follow_path khong san sang!')
            return False, 0.0, 0.0

        pose = self.wait_for_pose(3.0)
        pts = list(waypoints)
        if pose is not None:
            # Noi tu vi tri hien tai vao dinh dau tien cua vong luoi
            if math.hypot(pose[0] - pts[0][0], pose[1] - pts[0][1]) > 0.15:
                pts = [pose] + pts

        dense = densify_polyline(pts, step=step)
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        now_msg = self.get_clock().now().to_msg()
        path_msg.header.stamp = now_msg

        for x, y, yaw in dense:
            ps = PoseStamped()
            ps.header.frame_id = 'map'
            ps.header.stamp = now_msg
            ps.pose.position.x = float(x)
            ps.pose.position.y = float(y)
            ps.pose.orientation.z = math.sin(yaw / 2.0)
            ps.pose.orientation.w = math.cos(yaw / 2.0)
            path_msg.poses.append(ps)

        goal = FollowPath.Goal()
        goal.path = path_msg
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'general_goal_checker'

        total_len = polyline_length(pts)
        self.cte_samples.clear()
        self.scan_latencies.clear()
        self.active_polyline = pts

        self.get_logger().info(
            f'[{self.ns}] Sending FollowPath: {len(pts)} corners, {len(dense)} poses, length={total_len:.2f} m'
        )
        t_start = time.time()
        send_fut = self.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_fut, timeout_sec=10.0)
        goal_handle = send_fut.result()
        if not goal_handle or not goal_handle.accepted:
            self.get_logger().error(f'[{self.ns}] FollowPath goal REJECTED!')
            self.active_polyline = None
            return False, total_len, 0.0

        res_fut = goal_handle.get_result_async()
        last_log = time.time()
        while rclpy.ok() and not res_fut.done():
            rclpy.spin_once(self, timeout_sec=0.1)
            if time.time() - last_log >= 3.0 and self.current_xy:
                cte_now = self.cte_samples[-1] if self.cte_samples else 0.0
                self.get_logger().info(
                    f'[{self.ns}] t={time.time()-t_start:4.1f}s | pos=({self.current_xy[0]:.2f}, {self.current_xy[1]:.2f}) '
                    f'| cte={cte_now:.3f} m'
                )
                last_log = time.time()

        t_actual = time.time() - t_start
        self.active_polyline = None
        result = res_fut.result()
        ok = (result is not None and result.status == 4)  # STATUS_SUCCEEDED = 4
        cte_mean = sum(self.cte_samples) / len(self.cte_samples) if self.cte_samples else 0.0
        cte_max = max(self.cte_samples) if self.cte_samples else 0.0
        scan_max = max(self.scan_latencies) if self.scan_latencies else 0.0
        v_eff = total_len / t_actual if t_actual > 0 else 0.0

        self.get_logger().info(
            f'[{self.ns}] {"OK" if ok else f"FAIL({result.status if result else -1})"} | '
            f'len={total_len:.2f}m | t={t_actual:.1f}s | v_eff={v_eff:.3f}m/s | '
            f'CTE mean={cte_mean:.3f}m, max={cte_max:.3f}m | scan_lat_max={scan_max:.1f}ms'
        )
        return ok, total_len, t_actual


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', required=True, help='Namespace, vd: /robot1')
    p.add_argument('--preset', choices=['r1', 'r2', 'r3'], required=True)
    p.add_argument('--step', type=float, default=0.15)
    args = p.parse_args()

    rclpy.init()
    node = GridPathFollower(args.ns)
    try:
        segments = PRESETS[args.preset]
        all_ok = True
        total_len_all = 0.0
        t_actual_all = 0.0
        all_cte = []
        max_scan = 0.0
        for idx, seg in enumerate(segments, 1):
            node.get_logger().info(f'[{args.ns}] === Segment {idx}/{len(segments)} ===')
            ok, seg_len, seg_t = node.follow_polyline(seg, step=args.step)
            total_len_all += seg_len
            t_actual_all += seg_t
            all_cte.extend(node.cte_samples)
            if node.scan_latencies:
                max_scan = max(max_scan, max(node.scan_latencies))
            if not ok:
                all_ok = False
                break

        log_dir = os.path.expanduser('~/New_Era/ROS2-Learning/logs')
        os.makedirs(log_dir, exist_ok=True)
        ts = datetime.now().strftime('%Y%m%d_%H%M%S')
        csv_path = os.path.join(log_dir, f'{args.ns.strip("/")}_grid_follow_{ts}.csv')
        cte_mean = sum(all_cte) / len(all_cte) if all_cte else 0.0
        cte_max = max(all_cte) if all_cte else 0.0
        v_eff = total_len_all / t_actual_all if t_actual_all > 0 else 0.0
        with open(csv_path, 'w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['timestamp', 'robot_ns', 'preset', 'status', 'path_len_m', 't_actual_s',
                        'v_eff_mps', 'cte_mean_m', 'cte_max_m', 'scan_lat_max_ms'])
            w.writerow([datetime.now().isoformat(timespec='seconds'), args.ns, args.preset,
                        'OK' if all_ok else 'FAIL', f'{total_len_all:.3f}', f'{t_actual_all:.2f}',
                        f'{v_eff:.3f}', f'{cte_mean:.3f}', f'{cte_max:.3f}', f'{max_scan:.1f}'])
        node.get_logger().info(
            f'[{args.ns}] SUMMARY: {"OK" if all_ok else "FAIL"} | len={total_len_all:.2f}m | '
            f't={t_actual_all:.1f}s | v_eff={v_eff:.3f}m/s | CTE mean={cte_mean:.3f}m, max={cte_max:.3f}m | Saved: {csv_path}'
        )
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
