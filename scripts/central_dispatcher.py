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
import signal
import time
import yaml
from collections import deque
from dataclasses import dataclass, field
from datetime import datetime
from typing import Dict, List, Optional, Tuple

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy, qos_profile_sensor_data
from builtin_interfaces.msg import Duration
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TwistStamped
from irobot_create_msgs.msg import AudioNote, AudioNoteVector
from nav_msgs.msg import Odometry, Path
from nav2_msgs.action import FollowPath
from sensor_msgs.msg import LaserScan
from tf2_msgs.msg import TFMessage


# Luoi mac dinh 3x4 (2 chieu, buoc 1.20m = 2 vien gach 60x60cm)
GRID_X_3 = [-11.60, -10.40, -9.20]
GRID_Y_4 = [-15.80, -17.00, -18.20, -19.40]

# Luoi 4x4 cho che do 1 chieu (--directed, lien thong manh: cot chan +r, cot le -r; hang chan -c, hang le +c)
GRID_X_4 = [-11.80, -10.80, -9.80, -8.80]

GRID_X = list(GRID_X_3)
GRID_Y = list(GRID_Y_4)
CUSTOM_CELLS: Optional[Dict[Tuple[int, int], Tuple[float, float]]] = None
GRID_COLS = len(GRID_X)
GRID_ROWS = len(GRID_Y)
HOME_YAW_RAD = -math.pi / 2.0

STATIONS_3x4 = {
    'R1': (0, 0), 'R2': (1, 0), 'R3': (2, 0),
    'P1': (0, 1), 'P2': (1, 1), 'P3': (2, 1),
    'C1': (0, 2), 'C2': (1, 2), 'C3': (2, 2),
    'D1': (0, 3), 'D2': (1, 3), 'D3': (2, 3),
}

STATIONS_4x4 = {
    'R1': (0, 0), 'R2': (1, 0), 'R3': (2, 0),  # Parking hang 0 (bo trong goc (3,0) lam lan thoat chung cot 3!)
    'P1': (0, 1), 'P2': (2, 1), 'P3': (3, 1),  # Pickup hang 1
    'C1': (1, 2), 'C2': (2, 2), 'C3': (3, 2),  # Chute hang 2
    'D1': (0, 3), 'D2': (1, 3), 'D3': (3, 3),  # Chute/Drop hang 3
}

STATIONS = dict(STATIONS_3x4)

# 6 don hang chuan kho phan loai Single-Load: 100% nhan tai Tram Cap (P1-P3) -> tra tai Chute (C1-C3, D1-D3)
DEFAULT_TASKS = [
    ('T1', 'P1', 'D1'),
    ('T2', 'P2', 'C2'),
    ('T3', 'P3', 'D3'),
    ('T4', 'P1', 'C1'),
    ('T5', 'P2', 'D2'),
    ('T6', 'P3', 'C3'),
]


def wrap_pi(a: float) -> float:
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_yaw(q) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def cell_to_xy(cell: Tuple[int, int]) -> Tuple[float, float]:
    if CUSTOM_CELLS is not None:
        return CUSTOM_CELLS[cell]
    return GRID_X[cell[0]], GRID_Y[cell[1]]


def nearest_cell(x: float, y: float) -> Tuple[int, int]:
    if CUSTOM_CELLS is not None:
        return min(CUSTOM_CELLS.keys(), key=lambda c: math.hypot(CUSTOM_CELLS[c][0] - x, CUSTOM_CELLS[c][1] - y))
    best_c = min(range(len(GRID_X)), key=lambda c: abs(GRID_X[c] - x))
    best_r = min(range(len(GRID_Y)), key=lambda r: abs(GRID_Y[r] - y))
    return (best_c, best_r)


def grid_neighbors(c: int, r: int, directed: bool = False) -> List[Tuple[int, int]]:
    nx, ny = GRID_COLS, GRID_ROWS
    if not directed:
        cands = [(c, r + 1), (c, r - 1), (c + 1, r), (c - 1, r)]
    else:
        dr = 1 if (c % 2 == 0) else -1
        dc = -1 if (r % 2 == 0) else 1
        cands = [(c, r + dr), (c + dc, r)]
    return [(nc, nr) for nc, nr in cands if 0 <= nc < nx and 0 <= nr < ny]


def bfs_grid(start: Tuple[int, int], goal: Tuple[int, int], blocked: set,
             directed: bool = False) -> Optional[List[Tuple[int, int]]]:
    if start == goal:
        return [start]
    q = deque([(start, [start])])
    visited = {start}
    while q:
        (c, r), path = q.popleft()
        for nxt in grid_neighbors(c, r, directed=directed):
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
    # Pose 20Hz (tu map->odom + odom hoac truc tiep tu tb4_localizer /<ns>/pose)
    pose_xy: Optional[Tuple[float, float]] = None
    pose_yaw: float = -1.5708
    pose_rx_t: float = 0.0
    tf_map_odom: Optional[Tuple[float, float, float]] = None
    odom_pose: Optional[Tuple[float, float, float]] = None
    odom_vx: float = 0.0
    odom_wz: float = 0.0
    front_blocked: bool = False
    last_vx: float = 0.0
    last_wz: float = 0.0
    last_cmd_t: float = 0.0

    status: str = 'IDLE'  # IDLE, MOVING, WAITING_LOCK, SERVICING, ALIGN_HOME, DONE
    direct_phase: str = 'ROTATE'  # ROTATE, DRIVE
    edge_start_t: float = 0.0
    service_until_t: float = 0.0
    service_stage: str = ''  # PICKUP or DROPOFF
    task_id: Optional[str] = None
    task_waypoints: List[Tuple[int, int]] = field(default_factory=list)
    task_wp_kinds: List[str] = field(default_factory=list)  # 'PICKUP', 'DROPOFF', 'HOME'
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
                 v_nom: float = 0.22, dry_run: bool = False, direct: bool = False,
                 directed: bool = False, use_ramp: bool = True, max_w: float = 0.35,
                 max_accel_v: float = 0.25, max_accel_w: float = 0.60, service_time: float = 2.0,
                 pose_source: str = 'tf', pose_topic: str = 'pose_kltn',
                 deadlock_timeout: float = 2.5, early_release_m: float = 0.0):
        super().__init__('central_fleet_dispatcher')
        self.v_nom = v_nom
        self.dry_run = dry_run
        self.direct = direct
        self.directed = directed
        self.use_ramp = use_ramp
        self.max_w = max_w
        self.max_accel_v = max_accel_v
        self.max_accel_w = max_accel_w
        self.service_time = service_time
        self.pose_source = pose_source  # 'tf' (AMCL/SLAM) or 'localizer' (tb4_localizer /<ns>/pose)
        self.deadlock_timeout = deadlock_timeout
        self.early_release_m = early_release_m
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
        self.audio_pubs: Dict[str, object] = {}
        self.cell_owner: Dict[Tuple[int, int], str] = {}

        for ns, home in robots:
            st = RobotState(ns=ns, home_cell=home, current_cell=home)
            self.robots[ns] = st
            self.cell_owner[home] = ns
            if not dry_run:
                self.audio_pubs[ns] = self.create_publisher(AudioNoteVector, f'{ns}/cmd_audio', 10)
                self.create_subscription(
                    LaserScan, f'{ns}/scan',
                    lambda msg, n=ns: self._on_scan(n, msg), qos_profile_sensor_data
                )
                if pose_source == 'localizer':
                    # tb4_localizer phat /<ns>/<pose_topic> (mac dinh pose_kltn, tach biet voi RPi /pose)
                    self.create_subscription(
                        PoseWithCovarianceStamped, f'{ns}/{pose_topic}',
                        lambda msg, n=ns: self._on_localizer_pose(n, msg), 10
                    )
                else:
                    self.create_subscription(
                        PoseWithCovarianceStamped, f'{ns}/amcl_pose',
                        lambda msg, n=ns: self._on_amcl(n, msg), amcl_qos
                    )
                if direct:
                    self.cmd_pubs[ns] = self.create_publisher(TwistStamped, f'{ns}/cmd_vel', 10)
                    # Luon subscribe /odom de ghi van toc thuc (vx, wz) phuc vu Real-to-Sim replay 10 Hz
                    self.create_subscription(
                        Odometry, f'{ns}/odom',
                        lambda msg, n=ns: self._on_odom(n, msg), qos_profile_sensor_data
                    )
                    if pose_source != 'localizer':
                        self.create_subscription(
                            TFMessage, f'{ns}/tf',
                            lambda msg, n=ns: self._on_tf(n, msg), 20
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
        st.odom_vx = float(msg.twist.twist.linear.x)
        st.odom_wz = float(msg.twist.twist.angular.z)
        if self.pose_source != 'localizer':
            p = msg.pose.pose.position
            q = msg.pose.pose.orientation
            st.odom_pose = (p.x, p.y, quat_to_yaw(q))
            self._update_composed_pose(st)

    def _on_localizer_pose(self, ns: str, msg: PoseWithCovarianceStamped):
        st = self.robots[ns]
        x, y = msg.pose.pose.position.x, msg.pose.pose.position.y
        st.pose_xy = (x, y)
        st.pose_yaw = quat_to_yaw(msg.pose.pose.orientation)
        st.pose_rx_t = time.time()
        if st.active_edge is not None and st.direct_phase == 'DRIVE':
            st.cte_samples.append(point_to_seg_dist(x, y, st.active_edge[0], st.active_edge[1]))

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

    def _play_beep(self, ns: str, kind: str):
        """Phat tieng bip ngan tren loa Create 3: PICKUP = 1 bip cao, DROPOFF = 2 bip doi."""
        if self.dry_run or ns not in self.audio_pubs:
            return
        msg = AudioNoteVector()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.append = False
        if kind == 'PICKUP':
            msg.notes = [AudioNote(frequency=880, max_runtime=Duration(sec=0, nanosec=180_000_000))]
        else:  # DROPOFF
            msg.notes = [
                AudioNote(frequency=660, max_runtime=Duration(sec=0, nanosec=140_000_000)),
                AudioNote(frequency=990, max_runtime=Duration(sec=0, nanosec=160_000_000)),
            ]
        self.audio_pubs[ns].publish(msg)

    def _pub_cmd(self, ns: str, vx: float, wz: float, immediate: bool = False):
        if self.dry_run or ns not in self.cmd_pubs:
            return
        st = self.robots[ns]
        now = time.time()
        if self.use_ramp and not immediate and st.last_cmd_t > 0.0:
            dt = max(0.01, min(0.20, now - st.last_cmd_t))
            dv = self.max_accel_v * dt
            dw = self.max_accel_w * dt
            vx = max(st.last_vx - dv, min(st.last_vx + dv, float(vx)))
            wz = max(st.last_wz - dw, min(st.last_wz + dw, float(wz)))
        st.last_vx = float(vx)
        st.last_wz = float(wz)
        st.last_cmd_t = now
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
                    self._pub_cmd(ns, 0.0, 0.0, immediate=True)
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
        wait_lim = 15.0 if self.pose_source == 'localizer' else 4.0
        while (time.time() - t0) < wait_lim:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.pose_source == 'localizer':
                if all(r.pose_xy is not None for r in self.robots.values()):
                    break
            elif self.direct:
                if all(r.tf_map_odom is not None and r.odom_pose is not None for r in self.robots.values()):
                    break
            else:
                if all(r.pose_xy is not None for r in self.robots.values()):
                    break

        missing = [ns for ns, st in self.robots.items() if st.pose_xy is None]
        if self.pose_source == 'localizer' and missing:
            self.get_logger().error(
                f'Chua nhan duoc /<ns>/pose tu tb4_localizer cho {missing} sau {wait_lim:.0f}s -> huy chay an toan!'
            )
            return False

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
                st.task_wp_kinds = ['HOME']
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
        st.task_wp_kinds = ['PICKUP', 'DROPOFF']
        st.task_start_t = time.time()
        p1_path = bfs_grid(st.current_cell, pick_cell, blocked=set(), directed=self.directed) or [st.current_cell, pick_cell]
        p2_path = bfs_grid(pick_cell, drop_cell, blocked=set(), directed=self.directed) or [pick_cell, drop_cell]
        def path_len(pth):
            return sum(math.hypot(cell_to_xy(pth[i+1])[0]-cell_to_xy(pth[i])[0],
                                  cell_to_xy(pth[i+1])[1]-cell_to_xy(pth[i])[1]) for i in range(len(pth)-1))
        st.task_est_dist = path_len(p1_path) + path_len(p2_path)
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
            self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
            return
        if self.pose_source == 'localizer' and not self.dry_run and (time.time() - st.pose_rx_t) > 0.6:
            # Stale pose watchdog (docs/03_setup.md §6): dung xe ngay neu mat /<ns>/pose > 0.6s
            self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
            return

        if st.status == 'SERVICING':
            if self.direct:
                self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
            if self.dry_run or time.time() >= st.service_until_t:
                self.get_logger().info(f'  [{st.ns}] {st.service_stage} COMPLETE @ {st.current_cell} ({st.task_id})')
                st.status = 'IDLE'
                st.service_stage = ''
                if not st.task_waypoints and st.task_id is not None:
                    self._finish_task(st, 'OK')
                    self._assign_greedy(st)
            return

        if st.status == 'ALIGN_HOME':
            e_yaw = wrap_pi(HOME_YAW_RAD - st.pose_yaw)
            if abs(e_yaw) <= 0.07:  # +/- 4 deg
                self._pub_cmd(st.ns, 0.0, 0.0)
                st.status = 'DONE'
                self.get_logger().info(
                    f'[{st.ns}] ALIGNED HOME ({st.pose_xy[0]:.2f}, {st.pose_xy[1]:.2f}, '
                    f'yaw={math.degrees(st.pose_yaw):.1f} deg)'
                )
            else:
                wz = max(-self.max_w, min(self.max_w, 1.1 * e_yaw))
                if abs(wz) < 0.14:
                    wz = math.copysign(0.14, wz)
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
            if st.returning_home:
                # Neu timeout khi dang ve HOME, giu nguyen muc tieu de thu lai thay vi ALIGN_HOME giua duong
                st.returning_home = False
                st.task_id = None
                st.task_waypoints.clear()
                st.task_wp_kinds.clear()
            else:
                self._finish_task(st, 'FAIL_TIMEOUT')
            return

        if st.direct_phase == 'ROTATE':
            if abs(e_yaw) <= 0.06:  # +/- 3.4 deg -> khoa goc xong, chuyen sang di thang
                self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
                st.direct_phase = 'DRIVE'
            else:
                wz = max(-self.max_w, min(self.max_w, 1.1 * e_yaw))
                if abs(wz) < 0.14:
                    wz = math.copysign(0.14, wz)
                self._pub_cmd(st.ns, 0.0, wz)
        else:  # DRIVE
            # Neu lech goc qua 25 deg (vi du bi xo), quay lai pha ROTATE
            if abs(e_yaw) > 0.45:
                st.direct_phase = 'ROTATE'
                self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
                return
            # Early Lock Release: khi da roi tam o cu >= early_release_m trong pha DRIVE, nha khoa o cu som
            if (self.early_release_m > 0.0 and st.active_edge is not None
                    and self.cell_owner.get(st.current_cell) == st.ns):
                dist_old = math.hypot(x - st.active_edge[0][0], y - st.active_edge[0][1])
                if dist_old >= self.early_release_m:
                    del self.cell_owner[st.current_cell]
                    self.get_logger().info(
                        f'  [{st.ns}] EARLY RELEASE {st.current_cell} (cleared {dist_old:.2f}m)'
                    )
            # LiDAR Safety Stop
            if st.front_blocked:
                self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
                return
            vx = min(self.v_nom, max(0.08, 0.85 * dist))
            wz = max(-self.max_w, min(self.max_w, 1.3 * e_yaw))
            self._pub_cmd(st.ns, vx, wz)

    def _finish_task(self, st: RobotState, status_str: str):
        t_actual = time.time() - st.task_start_t
        t_est = st.task_est_dist / self.v_nom if self.v_nom > 0 else 0.0
        cte_mean = sum(st.cte_samples) / len(st.cte_samples) if st.cte_samples else 0.0
        scan_max = max(st.scan_latencies) if st.scan_latencies else 0.0
        if not st.returning_home:
            mode_val = ('direct_v4loc' if self.pose_source == 'localizer' else 'direct') if self.direct else 'mppi'
            row = {
                'timestamp': datetime.now().isoformat(timespec='seconds'),
                'robot_ns': st.ns,
                'mode': mode_val,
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
        st.task_wp_kinds.clear()

    def step_robot(self, st: RobotState):
        if st.status == 'SERVICING':
            if self.direct:
                self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
            if self.dry_run or time.time() >= st.service_until_t:
                self.get_logger().info(f'  [{st.ns}] {st.service_stage} COMPLETE @ {st.current_cell} ({st.task_id})')
                st.status = 'IDLE'
                st.service_stage = ''
                if not st.task_waypoints and st.task_id is not None:
                    self._finish_task(st, 'OK')
                    self._assign_greedy(st)
            return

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

        if st.task_waypoints and st.current_cell == st.task_waypoints[0]:
            st.task_waypoints.pop(0)
            kind = st.task_wp_kinds.pop(0) if st.task_wp_kinds else 'HOME'
            if kind in ('PICKUP', 'DROPOFF') and self.service_time > 0.0:
                self._play_beep(st.ns, kind)
                st.status = 'SERVICING'
                st.service_stage = kind
                st.service_until_t = time.time() + self.service_time
                if self.direct:
                    self._pub_cmd(st.ns, 0.0, 0.0, immediate=True)
                self.get_logger().info(
                    f'  [{st.ns}] {kind} START @ {st.current_cell} (wait {self.service_time:.1f}s + beep) [{st.task_id}]'
                )
                return

        if not st.task_waypoints:
            if st.task_id is not None:
                self._finish_task(st, 'OK')
            self._assign_greedy(st)
            if not st.task_waypoints:
                return

        target_cell = st.task_waypoints[0]
        # Khi directed=True: TUYET DOI tuan thu 100% lan 1 chieu (khong bao gio pha luat di nguoc chieu!)
        # Neu /robot2 dang ve HOME (1,0) ma /robot1 chua ve (0,0), giu /robot2 cho truoc (1,0) de khong chan cua vao (0,0)
        if self.directed and st.returning_home and st.home_cell == (1, 0):
            r1 = self.robots.get('/robot1')
            if r1 is not None and r1.status != 'DONE' and target_cell == (1, 0):
                if st.current_cell == (1, 1):
                    if self.direct:
                        self._pub_cmd(st.ns, 0.0, 0.0)
                    return

        others = {cell for cell, owner in self.cell_owner.items() if owner != st.ns}
        path = bfs_grid(st.current_cell, target_cell, blocked=others, directed=self.directed)
        if path is None:
            path = bfs_grid(st.current_cell, target_cell, blocked=set(), directed=self.directed)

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
                owner_st = self.robots.get(owner)
                woke_chain = False
                if owner_st is not None and owner_st.status == 'DONE':
                    woke_chain = self._try_wake_done_chain(owner, st.ns, {st.ns})

                # Duong du phong (Backup Detour): neu khong co duong 1 chieu tranh vat can
                # va xe phia truoc chua nhuong ngay (hoac da cho lau), tim duong vong qua o TRONG
                if not woke_chain and self.directed and (
                    (owner_st is not None and owner_st.status == 'DONE')
                    or (st.wait_start_t is not None and (time.time() - st.wait_start_t) > max(4.0, self.deadlock_timeout * 0.5))
                ):
                    backup = bfs_grid(st.current_cell, target_cell, blocked=others, directed=False)
                    if backup and len(backup) >= 2 and backup[1] not in self.cell_owner:
                        self.get_logger().warn(
                            f'  [{st.ns}] BACKUP DETOUR {st.current_cell} -> {backup[1]} (avoiding {nxt} held by {owner})'
                        )
                        if st.wait_start_t is not None:
                            st.wait_total_s += time.time() - st.wait_start_t
                            st.wait_start_t = None
                        self._send_edge(st, backup[1])
                        return

                if st.status != 'WAITING_LOCK':
                    st.status = 'WAITING_LOCK'
                    st.wait_start_t = time.time()
                    self.get_logger().info(f'  [{st.ns}] WAITING lock on {nxt} (held by {owner})')
                elif st.wait_start_t is not None and (time.time() - st.wait_start_t) > self.deadlock_timeout:
                    # Phat hien Deadlock: uu tien o trong theo lan 1 chieu; neu het thi dung o trong du phong (directed=False)
                    c, r = st.current_cell
                    free_cands = [
                        cand for cand in grid_neighbors(c, r, directed=self.directed)
                        if cand not in self.cell_owner
                    ]
                    if not free_cands:
                        free_cands = [
                            cand for cand in grid_neighbors(c, r, directed=False)
                            if cand not in self.cell_owner
                        ]
                    if free_cands:
                        cand = free_cands[0]
                        self.get_logger().warn(
                            f'  [{st.ns}] DEADLOCK BREAKER: stepping aside {st.current_cell} -> {cand} to yield!'
                        )
                        st.wait_total_s += time.time() - st.wait_start_t
                        st.wait_start_t = None
                        self._send_edge(st, cand)

    def _try_wake_done_chain(self, blocker_ns: str, requester_ns: str, visited: set) -> bool:
        """Goi day chuoi robot da DONE dang chan lan 1 chieu (uu tien duoi chuoi nhich truoc)."""
        if blocker_ns in visited:
            return False
        visited.add(blocker_ns)
        bst = self.robots.get(blocker_ns)
        if bst is None or bst.status != 'DONE':
            return False
        bc, br = bst.current_cell
        cands = grid_neighbors(bc, br, directed=self.directed)
        # 1) Uu tien o trong hop le theo dung lan 1 chieu
        for cand in cands:
            if cand not in self.cell_owner:
                self.get_logger().info(
                    f'  [{blocker_ns}] YIELD FROM HOME {bst.current_cell} -> {cand} (for {requester_ns})'
                )
                bst.status = 'IDLE'
                bst.returning_home = True
                bst.task_waypoints = [bst.home_cell]
                self._send_edge(bst, cand)
                return True
        # 2) Neu o tiep theo cung bi 1 xe DONE khac giu (vd: R4 bi R3 chan), goi day xe phia truoc
        for cand in cands:
            next_owner = self.cell_owner.get(cand)
            if next_owner and next_owner != requester_ns:
                if self._try_wake_done_chain(next_owner, blocker_ns, visited):
                    return True
        # 3) Duong du phong (Backup Yield): nhuong sang o trong lan can (co khoa mutex chong va cham)
        if self.directed:
            for cand in grid_neighbors(bc, br, directed=False):
                if cand not in self.cell_owner:
                    self.get_logger().warn(
                        f'  [{blocker_ns}] BACKUP YIELD FROM HOME {bst.current_cell} -> {cand} (for {requester_ns})'
                    )
                    bst.status = 'IDLE'
                    bst.returning_home = True
                    bst.task_waypoints = [bst.home_cell]
                    self._send_edge(bst, cand)
                    return True
        return False

    def run(self):
        if not self.wait_ready():
            return
        self.mission_start_t = time.time()
        mode_str = (
            'DIRECT+tb4_localizer (V4)' if (self.direct and self.pose_source == 'localizer')
            else ('DIRECT (Rotate->Straight)' if self.direct else 'MPPI (FollowPath)')
        )
        self.get_logger().info(f'=== START CENTRAL DISPATCHER [{mode_str}] ({len(self.pending_tasks)} tasks, {len(self.robots)} robots) ===')
        traj_samples = []
        last_traj_t = 0.0
        try:
            while rclpy.ok():
                if not self.dry_run:
                    rclpy.spin_once(self, timeout_sec=0.02)
                now_t = time.time()
                for st in self.robots.values():
                    if st.status != 'DONE':
                        self.step_robot(st)
                if not self.dry_run and (now_t - last_traj_t) >= 0.10:
                    last_traj_t = now_t
                    t_rel = round(now_t - self.mission_start_t, 2)
                    for st in self.robots.values():
                        if st.pose_xy is None:
                            continue
                        if st.status == 'WAITING_LOCK':
                            rstate = 'YIELD'
                        elif st.status == 'SERVICE_DWELL':
                            rstate = 'DWELL'
                        elif st.status == 'ALIGN_HOME':
                            rstate = 'TURN'
                        elif st.status == 'MOVING':
                            rstate = 'TURN' if st.direct_phase == 'ROTATE' else 'RUN'
                        else:
                            rstate = 'READY'
                        tid = st.task_id if st.task_id else ('HOME' if st.returning_home else 'IDLE')
                        traj_samples.append({
                            't_rel_s': f'{t_rel:.2f}',
                            'robot_ns': st.ns,
                            'x': f'{st.pose_xy[0]:.3f}',
                            'y': f'{st.pose_xy[1]:.3f}',
                            'yaw': f'{st.pose_yaw:.4f}',
                            'v_lin': f'{st.odom_vx:.3f}',
                            'w_ang': f'{st.odom_wz:.3f}',
                            'state': rstate,
                            'task_id': tid,
                        })
                if all(st.status == 'DONE' for st in self.robots.values()):
                    break
                if not self.dry_run:
                    time.sleep(0.03)
        finally:
            self.stop_all()
            if not self.dry_run and (self.completed_logs or traj_samples):
                log_dir = os.path.expanduser('~/New_Era/ROS2-Learning/logs')
                os.makedirs(log_dir, exist_ok=True)
                ts = datetime.now().strftime('%Y%m%d_%H%M%S')
                tag = ('v4loc' if self.pose_source == 'localizer' else 'direct') if self.direct else 'mppi'
                if self.completed_logs:
                    csv_path = os.path.join(log_dir, f'fleet_dispatcher_{tag}_{ts}.csv')
                    fields = ['timestamp', 'robot_ns', 'mode', 'task_id', 'status', 'd_grid_m', 't_est_s',
                              't_actual_s', 'delta_t_s', 'wait_lock_s', 'cte_mean_m', 'scan_lat_max_ms']
                    with open(csv_path, 'w', newline='') as f:
                        w = csv.DictWriter(f, fieldnames=fields)
                        w.writeheader()
                        w.writerows(self.completed_logs)
                    self.get_logger().info(f'Saved fleet CSV: {csv_path}')
                if traj_samples:
                    traj_path = os.path.join(log_dir, f'fleet_traj_{tag}_{ts}.csv')
                    tfields = ['t_rel_s', 'robot_ns', 'x', 'y', 'yaw', 'v_lin', 'w_ang', 'state', 'task_id']
                    with open(traj_path, 'w', newline='') as f:
                        w = csv.DictWriter(f, fieldnames=tfields)
                        w.writeheader()
                        w.writerows(traj_samples)
                    self.get_logger().info(f'Saved 10Hz trajectory CSV: {traj_path} ({len(traj_samples)} rows)')

        makespan = time.time() - self.mission_start_t
        ok_cnt = sum(1 for r in self.completed_logs if r['status'] == 'OK')
        tput = (ok_cnt / (makespan / 60.0)) if makespan > 0 else 0.0
        self.get_logger().info(
            f'=== FLEET MISSION COMPLETE [{mode_str}]: {ok_cnt}/{len(self.completed_logs)} OK | '
            f'Makespan = {makespan:.1f} s | Throughput = {tput:.2f} tasks/min ==='
        )


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--direct', action='store_true', help='Dung Direct Grid Controller (Rotate->Straight + LiDAR Safety Stop)')
    p.add_argument('--directed', action='store_true', help='Dung mang lan 1 chieu luan phien 4x4 (chong doi dau truc dien)')
    p.add_argument('--grid-config', type=str, default='', help='File YAML toa do luoi tuy chinh (vd: config/grid_kltn_boxes_4x4.yaml)')
    p.add_argument('--no-ramp', action='store_true', help='Tat velocity ramp de doi chung A/B voi ban Day 05')
    p.add_argument('--max-w', type=float, default=0.35, help='Toc do xoay toi da (rad/s, mac dinh 0.35 chong truot gach bong)')
    p.add_argument('--service-time', type=float, default=2.0, help='Thoi gian dung thao tac nhan/tra hang (s, mac dinh 2.0s)')
    p.add_argument('--pose-source', type=str, choices=['tf', 'localizer'], default='tf',
                   help='Nguon pose: tf (AMCL/SLAM, V3) hoac localizer (tb4_localizer /<ns>/<pose-topic>, V4)')
    p.add_argument('--pose-topic', type=str, default=os.environ.get('KLTN_POSE_TOPIC', 'pose_kltn'),
                   help='Ten topic pose cho localizer (mac dinh pose_kltn de khong xung dot voi RPi /pose)')
    p.add_argument('--deadlock-timeout', type=float, default=2.5,
                   help='Nguong cho khoa truoc khi Step-Aside (s; 2.5s cho 2 chieu, khuyen nghi 15s cho 1 chieu)')
    p.add_argument('--early-release', type=float, default=0.0,
                   help='Nha khoa o cu som khi da roi tam >= gia tri nay (m; 0.0=tat, khuyen nghi 0.70m)')
    p.add_argument('--dry-run', action='store_true', help='Mo phong logic lap lich & khoa nut khong can robot')
    p.add_argument('--v-nom', type=float, default=0.22)
    p.add_argument('--robots', type=str, default='robot1,robot2,robot3',
                   help='Danh sach robot tham gia (vd: robot1,robot2,robot3 hoac robot1,robot2,robot3,robot4,robot5)')
    args = p.parse_args()

    global CUSTOM_CELLS, GRID_COLS, GRID_ROWS, HOME_YAW_RAD
    if args.grid_config:
        with open(os.path.expanduser(args.grid_config)) as f:
            gcfg = yaml.safe_load(f)
        GRID_COLS = int(gcfg['cols'])
        GRID_ROWS = int(gcfg['rows'])
        HOME_YAW_RAD = float(gcfg.get('wall_forward_yaw_rad', -math.pi / 2.0))
        CUSTOM_CELLS = {
            tuple(int(v) for v in k.split(',')): (float(xy[0]), float(xy[1]))
            for k, xy in gcfg['cells'].items()
        }
        STATIONS.clear()
        STATIONS.update({k: tuple(v) for k, v in gcfg['stations'].items()})
    elif args.directed:
        GRID_X[:] = GRID_X_4
        GRID_Y[:] = GRID_Y_4
        GRID_COLS, GRID_ROWS = len(GRID_X), len(GRID_Y)
        STATIONS.clear()
        STATIONS.update(STATIONS_4x4)

    req_names = [x.strip().lstrip('/') for x in args.robots.split(',') if x.strip()]
    robots = []
    for nm in req_names:
        st_key = nm.replace('robot', 'R')
        if st_key in STATIONS:
            robots.append((f'/{nm}', STATIONS[st_key]))
    if not robots:
        robots = [('/robot1', STATIONS['R1']), ('/robot2', STATIONS['R2']), ('/robot3', STATIONS['R3'])]
    tasks = list(DEFAULT_TASKS)
    if len(robots) >= 5:
        # Mo rong them 4 nhiem vu (tong 10 task) de ca 5 xe deu chay du 2 luot
        tasks.extend([
            ('T7', 'P1', 'C2'),
            ('T8', 'P2', 'D1'),
            ('T9', 'P3', 'C1'),
            ('T10', 'P1', 'D3'),
        ])
    rclpy.init()
    node = CentralFleetDispatcher(
        robots, tasks, v_nom=args.v_nom, dry_run=args.dry_run,
        direct=args.direct, directed=args.directed, use_ramp=(not args.no_ramp),
        max_w=args.max_w, service_time=args.service_time,
        pose_source=args.pose_source, pose_topic=args.pose_topic,
        deadlock_timeout=args.deadlock_timeout,
        early_release_m=args.early_release
    )
    def _on_sigterm(_signum, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, _on_sigterm)
    try:
        node.run()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
