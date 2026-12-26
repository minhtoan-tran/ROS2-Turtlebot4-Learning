#!/usr/bin/env python3
"""
Central Fleet Dispatcher (KLTN - 3 TurtleBot 4 tren san KLTN, luoi 3x4 buoc 1.20m = 2 vien gach).

Ho tro 2 che do dieu khien:
  1) Mac dinh (Nav2 FollowPath / MPPI): gui tung canh thang vao /<ns>/follow_path.
  2) --direct (Direct Grid Controller - Khuyen dung cho kho phan loai luoi):
       - Xoay tai cho dung goc 90 deg (+/-3.5 deg) -> Di thang bam duong ke (dung ban kinh 7cm)
       - Pose 20Hz muot bang cach ghep T(map->odom) tu /<ns>/tf voi /<ns>/odom
       - Co LiDAR Safety Stop (phanh dung neu co vat can < 0.45m phia truoc +/-30 deg)
       - Khong phu thuoc Nav2, 0 dong tac thua/danh vong, ve HOME tu xoay mui thang -Y!
"""
import argparse
import csv
import math
import os
import time
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


# Luoi 3x4 theo dung buoc 2 vien gach 60x60cm = 1.20m
GRID_X = [-11.60, -10.40, -9.20]
GRID_Y = [-15.80, -17.00, -18.20, -19.40]

STATIONS = {
    'R1': (0, 0), 'R2': (1, 0), 'R3': (2, 0),  # Parking (gan ban ngoi)
    'P1': (0, 1), 'P2': (1, 1), 'P3': (2, 1),  # Pickup row 1
    'C1': (0, 2), 'C2': (1, 2), 'C3': (2, 2),  # Chute row 2
    'D1': (0, 3), 'D2': (1, 3), 'D3': (2, 3),  # Drop/Chute row 3
}

DEFAULT_TASKS = [
    ('T1', 'P1', 'D1'),
    ('T2', 'P2', 'C2'),
    ('T3', 'P3', 'D3'),
    ('T4', 'C1', 'P2'),
    ('T5', 'D2', 'P1'),
    ('T6', 'C3', 'P3'),
]


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cell_to_xy(cell: Tuple[int, int]) -> Tuple[float, float]:
    return GRID_X[cell[0]], GRID_Y[cell[1]]


def nearest_cell(x: float, y: float) -> Tuple[int, int]:
    best_c = min(range(len(GRID_X)), key=lambda c: abs(GRID_X[c] - x))
    best_r = min(range(len(GRID_Y)), key=lambda r: abs(GRID_Y[r] - y))
    return (best_c, best_r)


def bfs_grid(start: Tuple[int, int], goal: Tuple[int, int], blocked: set) -> Optional[List[Tuple[int, int]]]:
    if start == goal:
        return [start]
    q = deque([(start, [start])])
    visited = {start}
    while q:
        (c, r), path = q.popleft()
        for dc, dr in [(0, 1), (0, -1), (1, 0), (-1, 0)]:
            nc, nr = c + dc, r + dr
            if 0 <= nc < len(GRID_X) and 0 <= nr < len(GRID_Y):
                nxt = (nc, nr)
                if nxt in visited:
                    continue
                if nxt in blocked and nxt != goal:
                    continue
                if nxt == goal:
                    return path + [nxt]
                visited.add(nxt)
                q.append((nxt, path + [nxt]))
    return None


def densify_segment(p0: Tuple[float, float], p1: Tuple[float, float], step: float = 0.15):
    dx, dy = p1[0] - p0[0], p1[1] - p0[1]
    dist = math.hypot(dx, dy)
    if dist < 1e-4:
        return []
    yaw = math.atan2(dy, dx)
    n = max(2, int(math.ceil(dist / step)))
    return [(p0[0] + (k / n) * dx, p0[1] + (k / n) * dy, yaw) for k in range(n + 1)]


def point_to_seg_dist(px, py, p0, p1):
    abx, aby = p1[0] - p0[0], p1[1] - p0[1]
    ab2 = abx * abx + aby * aby
    if ab2 < 1e-9:
        return math.hypot(px - p0[0], py - p0[1])
    t = max(0.0, min(1.0, ((px - p0[0]) * abx + (py - p0[1]) * aby) / ab2))
    return math.hypot(px - (p0[0] + t * abx), py - (p0[1] + t * aby))


@dataclass
class RobotState:
    ns: str
    home_cell: Tuple[int, int]
    current_cell: Tuple[int, int]
    reserved_cell: Optional[Tuple[int, int]] = None
    # Pose 20Hz (tu map->odom + odom) hoac fallback amcl_pose
    pose_xy: Optional[Tuple[float, float]] = None
    pose_yaw: float = -1.5708
    tf_map_odom: Optional[Tuple[float, float, float]] = None
    odom_pose: Optional[Tuple[float, float, float]] = None
    front_blocked: bool = False

    status: str = 'IDLE'  # IDLE, MOVING, WAITING_LOCK, ALIGN_HOME, DONE
    direct_phase: str = 'ROTATE'  # ROTATE, DRIVE
    edge_start_t: float = 0.0
    task_id: Optional[str] = None
    task_waypoints: List[Tuple[int, int]] = field(default_factory=list)
    active_edge: Optional[Tuple[Tuple[float, float], Tuple[float, float]]] = None
    goal_future: object = None
    result_future: object = None
    task_start_t: float = 0.0
    task_est_dist: float = 0.0
    wait_start_t: Optional[float] = None
    wait_total_s: float = 0.0
    cte_samples: List[float] = field(default_factory=list)
    scan_latencies: List[float] = field(default_factory=list)
    returning_home: bool = False


class CentralFleetDispatcher(Node):
    def __init__(self, robots: List[Tuple[str, Tuple[int, int]]], tasks: List[Tuple[str, str, str]],
                 v_nom: float = 0.22, dry_run: bool = False, direct: bool = False):
        super().__init__('central_fleet_dispatcher')
        self.v_nom = v_nom
        self.dry_run = dry_run
        self.direct = direct
        self.pending_tasks = list(tasks)
        self.completed_logs = []
        self.mission_start_t = time.time()

        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=1,
            reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )

        self.robots: Dict[str, RobotState] = {}
        self.action_clients: Dict[str, ActionClient] = {}
        self.cmd_pubs: Dict[str, object] = {}
        self.cell_owner: Dict[Tuple[int, int], str] = {}

        for ns, home in robots:
            st = RobotState(ns=ns, home_cell=home, current_cell=home)
            self.robots[ns] = st
            self.cell_owner[home] = ns
            if not dry_run:
                self.create_subscription(
                    PoseWithCovarianceStamped, f'{ns}/amcl_pose',
                    lambda msg, n=ns: self._on_amcl(n, msg), amcl_qos
                )
                self.create_subscription(
                    LaserScan, f'{ns}/scan',
                    lambda msg, n=ns: self._on_scan(n, msg), qos_profile_sensor_data
                )
                if direct:
                    self.cmd_pubs[ns] = self.create_publisher(TwistStamped, f'{ns}/cmd_vel', 10)
                    self.create_subscription(
                        TFMessage, f'{ns}/tf',
                        lambda msg, n=ns: self._on_tf(n, msg), 20
                    )
                    self.create_subscription(
                        Odometry, f'{ns}/odom',
                        lambda msg, n=ns: self._on_odom(n, msg), qos_profile_sensor_data
                    )
                else:
                    self.action_clients[ns] = ActionClient(self, FollowPath, f'{ns}/follow_path')

    def _update_composed_pose(self, st: RobotState):
        if st.tf_map_odom is not None and st.odom_pose is not None:
            tx, ty, y_mo = st.tf_map_odom
            ox, oy, y_ob = st.odom_pose
            c, s = math.cos(y_mo), math.sin(y_mo)
            x = tx + ox * c - oy * s
            y = ty + ox * s + oy * c
            st.pose_xy = (x, y)
            st.pose_yaw = wrap_pi(y_mo + y_ob)
            if st.active_edge is not None and st.direct_phase == 'DRIVE':
                st.cte_samples.append(point_to_seg_dist(x, y, st.active_edge[0], st.active_edge[1]))

    def _on_tf(self, ns: str, msg: TFMessage):
        st = self.robots[ns]
        for tr in msg.transforms:
            if tr.header.frame_id.strip('/') == 'map' and tr.child_frame_id.strip('/') == 'odom':
                t = tr.transform.translation
                q = tr.transform.rotation
                st.tf_map_odom = (t.x, t.y, quat_to_yaw(q))
                self._update_composed_pose(st)

    def _on_odom(self, ns: str, msg: Odometry):
        st = self.robots[ns]
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        st.odom_pose = (p.x, p.y, quat_to_yaw(q))
        self._update_composed_pose(st)

    def _on_amcl(self, ns: str, msg: PoseWithCovarianceStamped):
        st = self.robots[ns]
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        if not self.direct or st.tf_map_odom is None:
            st.pose_xy = (x, y)
            st.pose_yaw = quat_to_yaw(msg.pose.pose.orientation)
            if st.active_edge is not None:
                st.cte_samples.append(point_to_seg_dist(x, y, st.active_edge[0], st.active_edge[1]))

    def _on_scan(self, ns: str, msg: LaserScan):
        st = self.robots[ns]
        now = self.get_clock().now().nanoseconds * 1e-9
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if stamp > 0:
            st.scan_latencies.append((now - stamp) * 1000.0)
        if self.direct:
            # TB4 rplidar_link yaw = +pi/2 so voi base_link -> angle_base = angle_scan + pi/2
            close_hits = 0
            ang = msg.angle_min
            inc = msg.angle_increment
            for r in msg.ranges:
                if math.isfinite(r) and 0.20 < r < 0.45:
                    ang_base = wrap_pi(ang + math.pi / 2.0)
                    if abs(ang_base) <= 0.52:  # +/- 30 deg phia truoc mui xe
                        close_hits += 1
                ang += inc
            st.front_blocked = (close_hits >= 4)

    def _pub_cmd(self, ns: str, vx: float, wz: float):
        if self.dry_run or ns not in self.cmd_pubs:
            return
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = 'base_link'
        tw.twist.linear.x = float(vx)
        tw.twist.angular.z = float(wz)
        self.cmd_pubs[ns].publish(tw)

    def stop_all(self):
        if self.direct and not self.dry_run:
            for _ in range(5):
                for ns in self.robots:
                    self._pub_cmd(ns, 0.0, 0.0)
                time.sleep(0.03)

    def wait_ready(self):
        if self.dry_run:
            return True
        if not self.direct:
            for ns, cli in self.action_clients.items():
                self.get_logger().info(f'Waiting for {ns}/follow_path ...')
                if not cli.wait_for_server(timeout_sec=10.0):
                    self.get_logger().error(f'{ns}/follow_path NOT available!')
                    return False
        t0 = time.time()
        while (time.time() - t0) < 4.0:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.direct:
                if all(r.tf_map_odom is not None and r.odom_pose is not None for r in self.robots.values()):
                    break
            else:
                if all(r.pose_xy is not None for r in self.robots.values()):
                    break

        self.cell_owner.clear()
        for ns, st in self.robots.items():
            if st.pose_xy is not None:
                c = nearest_cell(*st.pose_xy)
                st.current_cell = c
                self.get_logger().info(
                    f'[{ns}] Initial pose ({st.pose_xy[0]:.2f}, {st.pose_xy[1]:.2f}, '
                    f'yaw={math.degrees(st.pose_yaw):.0f} deg) -> grid cell {c}'
                )
            else:
                self.get_logger().warn(f'[{ns}] Chua nhan duoc pose ban dau!')
            self.cell_owner[st.current_cell] = ns
        return True

    def _assign_greedy(self, st: RobotState):
        if not self.pending_tasks:
            if st.current_cell != st.home_cell and not st.returning_home:
                st.returning_home = True
                st.task_id = f'HOME_{st.ns.strip("/")}'
                st.task_waypoints = [st.home_cell]
                st.task_start_t = time.time()
                st.task_est_dist = (abs(st.current_cell[0]-st.home_cell[0]) + abs(st.current_cell[1]-st.home_cell[1])) * 1.20
                st.wait_total_s = 0.0
                st.cte_samples.clear()
                st.scan_latencies.clear()
                self.get_logger().info(f'[{st.ns}] All tasks dispatched -> returning home {st.home_cell}')
            else:
                if self.direct and not self.dry_run:
                    st.status = 'ALIGN_HOME'
                else:
                    st.status = 'DONE'
            return

        best_idx = min(
            range(len(self.pending_tasks)),
            key=lambda i: abs(STATIONS[self.pending_tasks[i][1]][0] - st.current_cell[0])
                          + abs(STATIONS[self.pending_tasks[i][1]][1] - st.current_cell[1])
        )
        tid, pick_name, drop_name = self.pending_tasks.pop(best_idx)
        pick_cell, drop_cell = STATIONS[pick_name], STATIONS[drop_name]
        st.task_id = f'{tid}:{pick_name}->{drop_name}'
        st.task_waypoints = [pick_cell, drop_cell]
        st.task_start_t = time.time()
        d1 = (abs(st.current_cell[0]-pick_cell[0]) + abs(st.current_cell[1]-pick_cell[1])) * 1.20
        d2 = (abs(pick_cell[0]-drop_cell[0]) + abs(pick_cell[1]-drop_cell[1])) * 1.20
        st.task_est_dist = d1 + d2
        st.wait_total_s = 0.0
        st.cte_samples.clear()
        st.scan_latencies.clear()
        self.get_logger().info(
            f'[{st.ns}] ASSIGNED {st.task_id} | start={st.current_cell} -> {pick_cell} -> {drop_cell} '
            f'| d_grid={st.task_est_dist:.2f}m, t_est={st.task_est_dist/self.v_nom:.1f}s'
        )

    def _send_edge(self, st: RobotState, nxt_cell: Tuple[int, int]):
        self.cell_owner[nxt_cell] = st.ns
        st.reserved_cell = nxt_cell
        p0 = cell_to_xy(st.current_cell)
        p1 = cell_to_xy(nxt_cell)
        st.active_edge = (p0, p1)
        st.status = 'MOVING'
        st.direct_phase = 'ROTATE'
        st.edge_start_t = time.time()

        if self.dry_run:
            self.get_logger().info(f'  [DRY] {st.ns}: {st.current_cell} -> {nxt_cell} ({st.task_id})')
            old = st.current_cell
            if self.cell_owner.get(old) == st.ns:
                del self.cell_owner[old]
            st.current_cell = nxt_cell
            st.reserved_cell = None
            st.active_edge = None
            st.status = 'IDLE'
            return

        if self.direct:
            self.get_logger().info(f'  [{st.ns}] DIRECT EDGE {st.current_cell} -> {nxt_cell} ({st.task_id})')
            return

        p_start = st.pose_xy if st.pose_xy is not None else p0
        dense = densify_segment(p_start, p1, step=0.15)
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
        st.goal_future = self.action_clients[st.ns].send_goal_async(goal)
        st.result_future = None
        self.get_logger().info(f'  [{st.ns}] EDGE {st.current_cell} -> {nxt_cell} ({st.task_id})')

    def _step_direct_control(self, st: RobotState):
        if st.pose_xy is None:
            self._pub_cmd(st.ns, 0.0, 0.0)
            return

        if st.status == 'ALIGN_HOME':
            e_yaw = wrap_pi(-math.pi / 2.0 - st.pose_yaw)
            if abs(e_yaw) <= 0.07:  # +/- 4 deg
                self._pub_cmd(st.ns, 0.0, 0.0)
                st.status = 'DONE'
                self.get_logger().info(
                    f'[{st.ns}] ALIGNED HOME ({st.pose_xy[0]:.2f}, {st.pose_xy[1]:.2f}, '
                    f'yaw={math.degrees(st.pose_yaw):.1f} deg)'
                )
            else:
                wz = max(-0.50, min(0.50, 1.3 * e_yaw))
                if abs(wz) < 0.16:
                    wz = math.copysign(0.16, wz)
                self._pub_cmd(st.ns, 0.0, wz)
            return

        # Dang MOVING trong che do --direct
        tx, ty = st.active_edge[1]
        x, y = st.pose_xy
        dx, dy = tx - x, ty - y
        dist = math.hypot(dx, dy)
        yaw_goal = math.atan2(dy, dx)
        e_yaw = wrap_pi(yaw_goal - st.pose_yaw)

        # Den dich canh (ban kinh 7cm)
        if dist <= 0.07:
            self._pub_cmd(st.ns, 0.0, 0.0)
            old = st.current_cell
            if self.cell_owner.get(old) == st.ns:
                del self.cell_owner[old]
            st.current_cell = st.reserved_cell
            st.reserved_cell = None
            st.active_edge = None
            st.status = 'IDLE'
            return

        # Timeout an toan cho 1 canh (25s)
        if (time.time() - st.edge_start_t) > 25.0:
            self._pub_cmd(st.ns, 0.0, 0.0)
            self.get_logger().warn(f'[{st.ns}] Direct edge timeout -> abort task')
            if st.reserved_cell and self.cell_owner.get(st.reserved_cell) == st.ns:
                del self.cell_owner[st.reserved_cell]
            st.reserved_cell = None
            st.active_edge = None
            st.status = 'IDLE'
            self._finish_task(st, 'FAIL_TIMEOUT')
            return

        if st.direct_phase == 'ROTATE':
            if abs(e_yaw) <= 0.06:  # +/- 3.4 deg -> khoa goc xong, chuyen sang di thang
                self._pub_cmd(st.ns, 0.0, 0.0)
                st.direct_phase = 'DRIVE'
            else:
                wz = max(-0.55, min(0.55, 1.3 * e_yaw))
                if abs(wz) < 0.16:
                    wz = math.copysign(0.16, wz)
                self._pub_cmd(st.ns, 0.0, wz)
        else:  # DRIVE
            # Neu lech goc qua 25 deg (vi du bi xo), quay lai pha ROTATE
            if abs(e_yaw) > 0.45:
                st.direct_phase = 'ROTATE'
                self._pub_cmd(st.ns, 0.0, 0.0)
                return
            # LiDAR Safety Stop
            if st.front_blocked:
                self._pub_cmd(st.ns, 0.0, 0.0)
                return
            vx = min(self.v_nom, max(0.08, 0.85 * dist))
            wz = max(-0.45, min(0.45, 1.5 * e_yaw))
            self._pub_cmd(st.ns, vx, wz)

    def _finish_task(self, st: RobotState, status_str: str):
        t_actual = time.time() - st.task_start_t
        t_est = st.task_est_dist / self.v_nom if self.v_nom > 0 else 0.0
        cte_mean = sum(st.cte_samples) / len(st.cte_samples) if st.cte_samples else 0.0
        scan_max = max(st.scan_latencies) if st.scan_latencies else 0.0
        if not st.returning_home:
            row = {
                'timestamp': datetime.now().isoformat(timespec='seconds'),
                'robot_ns': st.ns,
                'mode': 'direct' if self.direct else 'mppi',
                'task_id': st.task_id,
                'status': status_str,
                'd_grid_m': f'{st.task_est_dist:.2f}',
                't_est_s': f'{t_est:.2f}',
                't_actual_s': f'{t_actual:.2f}',
                'delta_t_s': f'{t_actual - t_est:+.2f}',
                'wait_lock_s': f'{st.wait_total_s:.2f}',
                'cte_mean_m': f'{cte_mean:.3f}',
                'scan_lat_max_ms': f'{scan_max:.1f}',
            }
            self.completed_logs.append(row)
            self.get_logger().info(
                f'[{st.ns}] FINISHED {st.task_id} ({status_str}) | d={st.task_est_dist:.2f}m | '
                f't_est={t_est:.1f}s | t_actual={t_actual:.1f}s | wait={st.wait_total_s:.1f}s | CTE={cte_mean:.3f}m'
            )
        st.task_id = None
        st.task_waypoints.clear()

    def step_robot(self, st: RobotState):
        if st.status == 'ALIGN_HOME':
            self._step_direct_control(st)
            return

        if st.status == 'MOVING':
            if self.direct:
                self._step_direct_control(st)
                return
            if st.goal_future is not None and st.goal_future.done():
                gh = st.goal_future.result()
                st.goal_future = None
                if gh and gh.accepted:
                    st.result_future = gh.get_result_async()
                else:
                    if st.reserved_cell and self.cell_owner.get(st.reserved_cell) == st.ns:
                        del self.cell_owner[st.reserved_cell]
                    st.reserved_cell = None
                    st.active_edge = None
                    st.status = 'IDLE'
                    self._finish_task(st, 'FAIL_REJECT')
                return

            if st.result_future is not None and st.result_future.done():
                res = st.result_future.result()
                st.result_future = None
                ok = (res is not None and res.status == 4)
                if ok:
                    old = st.current_cell
                    if self.cell_owner.get(old) == st.ns:
                        del self.cell_owner[old]
                    st.current_cell = st.reserved_cell
                    st.reserved_cell = None
                    st.active_edge = None
                    st.status = 'IDLE'
                else:
                    if st.reserved_cell and self.cell_owner.get(st.reserved_cell) == st.ns:
                        del self.cell_owner[st.reserved_cell]
                    st.reserved_cell = None
                    st.active_edge = None
                    st.status = 'IDLE'
                    self._finish_task(st, f'FAIL({res.status if res else -1})')
            return

        while st.task_waypoints and st.current_cell == st.task_waypoints[0]:
            st.task_waypoints.pop(0)

        if not st.task_waypoints:
            if st.task_id is not None:
                self._finish_task(st, 'OK')
            self._assign_greedy(st)
            if not st.task_waypoints:
                return

        target_cell = st.task_waypoints[0]
        others = {cell for cell, owner in self.cell_owner.items() if owner != st.ns}
        path = bfs_grid(st.current_cell, target_cell, blocked=others)
        if path is None:
            path = bfs_grid(st.current_cell, target_cell, blocked=set())

        if path and len(path) >= 2:
            nxt = path[1]
            owner = self.cell_owner.get(nxt)
            if owner is None or owner == st.ns:
                if st.wait_start_t is not None:
                    st.wait_total_s += time.time() - st.wait_start_t
                    st.wait_start_t = None
                self._send_edge(st, nxt)
            else:
                if self.direct:
                    self._pub_cmd(st.ns, 0.0, 0.0)
                if st.status != 'WAITING_LOCK':
                    st.status = 'WAITING_LOCK'
                    st.wait_start_t = time.time()
                    self.get_logger().info(f'  [{st.ns}] WAITING lock on {nxt} (held by {owner})')
                elif st.wait_start_t is not None and (time.time() - st.wait_start_t) > 2.5:
                    # Phat hien Deadlock (vi du A cho B & B cho A): tim o trong lan can de ne duong (step-aside)
                    c, r = st.current_cell
                    for dc, dr in [(0, -1), (0, 1), (1, 0), (-1, 0)]:
                        nc, nr = c + dc, r + dr
                        cand = (nc, nr)
                        if 0 <= nc < len(GRID_X) and 0 <= nr < len(GRID_Y) and cand not in self.cell_owner:
                            self.get_logger().warn(
                                f'  [{st.ns}] DEADLOCK BREAKER: stepping aside {st.current_cell} -> {cand} to yield!'
                            )
                            st.wait_total_s += time.time() - st.wait_start_t
                            st.wait_start_t = None
                            self._send_edge(st, cand)
                            break

    def run(self):
        if not self.wait_ready():
            return
        self.mission_start_t = time.time()
        mode_str = 'DIRECT (Rotate->Straight)' if self.direct else 'MPPI (FollowPath)'
        self.get_logger().info(f'=== START CENTRAL DISPATCHER [{mode_str}] ({len(self.pending_tasks)} tasks, {len(self.robots)} robots) ===')
        try:
            while rclpy.ok():
                if not self.dry_run:
                    rclpy.spin_once(self, timeout_sec=0.02)
                for st in self.robots.values():
                    if st.status != 'DONE':
                        self.step_robot(st)
                if all(st.status == 'DONE' for st in self.robots.values()):
                    break
                if not self.dry_run:
                    time.sleep(0.03)
        finally:
            self.stop_all()

        makespan = time.time() - self.mission_start_t
        ok_cnt = sum(1 for r in self.completed_logs if r['status'] == 'OK')
        tput = (ok_cnt / (makespan / 60.0)) if makespan > 0 else 0.0
        self.get_logger().info(
            f'=== FLEET MISSION COMPLETE [{mode_str}]: {ok_cnt}/{len(self.completed_logs)} OK | '
            f'Makespan = {makespan:.1f} s | Throughput = {tput:.2f} tasks/min ==='
        )

        if not self.dry_run:
            log_dir = os.path.expanduser('~/New_Era/ROS2-Learning/logs')
            os.makedirs(log_dir, exist_ok=True)
            ts = datetime.now().strftime('%Y%m%d_%H%M%S')
            tag = 'direct' if self.direct else 'mppi'
            csv_path = os.path.join(log_dir, f'fleet_dispatcher_{tag}_{ts}.csv')
            fields = ['timestamp', 'robot_ns', 'mode', 'task_id', 'status', 'd_grid_m', 't_est_s',
                      't_actual_s', 'delta_t_s', 'wait_lock_s', 'cte_mean_m', 'scan_lat_max_ms']
            with open(csv_path, 'w', newline='') as f:
                w = csv.DictWriter(f, fieldnames=fields)
                w.writeheader()
                w.writerows(self.completed_logs)
            self.get_logger().info(f'Saved fleet CSV: {csv_path}')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--direct', action='store_true', help='Dung Direct Grid Controller (Rotate->Straight + LiDAR Safety Stop)')
    p.add_argument('--dry-run', action='store_true', help='Mo phong logic lap lich & khoa nut khong can robot')
    p.add_argument('--v-nom', type=float, default=0.22)
    args = p.parse_args()

    robots = [
        ('/robot1', STATIONS['R1']),
        ('/robot2', STATIONS['R2']),
        ('/robot3', STATIONS['R3']),
    ]
    rclpy.init()
    node = CentralFleetDispatcher(robots, DEFAULT_TASKS, v_nom=args.v_nom, dry_run=args.dry_run, direct=args.direct)
    try:
        node.run()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
