#!/usr/bin/env python3
"""
V4 Fleet HMI Backend Server (Zero external pip dependencies — Python 3 stdlib + rclpy).

Cung cap:
  - Giam sat real-time 10 Hz qua SSE (/api/stream): pose /<ns>/pose (tb4_localizer),
    battery_state, dock_status, suc khoe localizer (on-wall, eps, NIS, gated),
    trang thai tien trinh (tb bridges, localizers, dispatcher), va log live.
  - On-demand LiDAR /<ns>/scan: chi subscribe khi nguoi dung bat "Inspect LiDAR" cho 1 xe.
  - Dieu khien tuong duong lenh ROS thuan (khong sua config RPi/hardware):
      * Start/Stop cau Zenoh (tb_all.sh)
      * Start/Stop V4 Localizers (run_v4_localizers.sh)
      * Sim-to-Real: Chay mo phong Dry-Run -> Trien khai doi xe that (run_v4_fleet.sh)
      * Real-to-Sim: Doc & phat lai (replay) cac file CSV thuc nghiem tren ban do 2D
      * E-STOP ALL: Dung dispatcher ngay lap tuc + phat TwistStamped = 0 toi ca 3 xe.
"""
import argparse
import base64
import collections
import csv
import glob
import io
import json
import math
import os
import queue
import re
import signal
import subprocess
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

import numpy as np
import yaml
from PIL import Image

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
    from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import BatteryState, LaserScan
    try:
        from irobot_create_msgs.msg import DockStatus
        HAS_DOCK_MSG = True
    except ImportError:
        HAS_DOCK_MSG = False
    HAS_ROS = True
except ImportError:
    HAS_ROS = False
    HAS_DOCK_MSG = False

ROOT_DIR = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
STATIC_DIR = os.path.join(os.path.dirname(__file__), 'static')
MAPS_DIR = os.path.join(ROOT_DIR, 'maps')
CONFIG_DIR = os.path.join(ROOT_DIR, 'config')
LOGS_DIR = os.path.join(ROOT_DIR, 'logs')
SCRIPTS_DIR = os.path.join(ROOT_DIR, 'scripts')
TB_SCRIPT = os.path.expanduser('~/ros2_ws/turtlebot4_zenoh_setup/laptop/tb_all.sh')

DEFAULT_MAP_YAML = os.path.join(MAPS_DIR, 'kltn_arena_v4_r2.yaml')
DEFAULT_GRID_YAML = os.path.join(CONFIG_DIR, 'grid_kltn_v4_r2_4x4.yaml')
LIVE_LOC_LOG = os.path.join(LOGS_DIR, 'live_v4_localizers.log')

ROBOTS = ['robot1', 'robot2', 'robot3', 'robot4', 'robot5']
DEFAULT_ACTIVE_ROBOTS = ['robot1', 'robot2', 'robot3']
POSE_TOPIC = os.environ.get('KLTN_POSE_TOPIC', 'pose_kltn')

LOC_STAT_RE = re.compile(
    r'\[(robot\d)\.localizer(?:_kltn)?\]: pose \(([^)]+)\) \| c ([0-9.]+) eps ([0-9.]+) cm on-wall (\d+)% '
    r'\| fixes (\d+) gated (\d+) skipped (\d+) icp-fail (\d+) \| NIS<95% (\d+)%'
)
LOC_GS_RE = re.compile(
    r'\[(robot\d)\.localizer(?:_kltn)?\]: global search \(([^)]+)\): \(([^)]+)\) on-wall (\d+)% score ([0-9.]+) rival ([^\s]+) -> (.+)'
)
DISP_ASSIGN_RE = re.compile(r'\[/(robot\d)\]\s+ASSIGNED\s+(\S+)')
DISP_EDGE_RE = re.compile(r'\[/(robot\d)\]\s+DIRECT EDGE\s+\((\d+),\s*(\d+)\)\s*->\s*\((\d+),\s*(\d+)\)\s*\(([^)]+)\)')
DISP_WAIT_RE = re.compile(r'\[/(robot\d)\]\s+WAITING lock on\s+\((\d+),\s*(\d+)\)')
DISP_DWELL_RE = re.compile(r'\[/(robot\d)\]\s+(PICKUP|DROPOFF) START @\s+\((\d+),\s*(\d+)\)')
DISP_HOME_RE = re.compile(r'\[/(robot\d)\]\s+(?:All tasks dispatched -> returning home|ALIGNED HOME)')
DISP_SAFETY_RE = re.compile(r'\[/(robot\d)\].*(?:SAFETY|OBSTACLE|STOP|STALE|timeout)', re.IGNORECASE)


def quat_to_yaw(q) -> float:
    siny = 2.0 * (q.w * q.z + q.x * q.y)
    cosy = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny, cosy)


def ros_env() -> dict:
    env = os.environ.copy()
    env.setdefault('ROS_DOMAIN_ID', '0')
    env['RMW_IMPLEMENTATION'] = 'rmw_cyclonedds_cpp'
    env['CYCLONEDDS_URI'] = f"file://{os.path.join(CONFIG_DIR, 'cyclonedds_multi.xml')}"
    return env


class FleetStateStore:
    """Thread-safe in-memory state store for telemetry, logs, and process handles."""

    def __init__(self, map_yaml: str, grid_yaml: str):
        self.lock = threading.RLock()
        self.map_yaml = map_yaml
        self.grid_yaml = grid_yaml
        self.active_robots = list(DEFAULT_ACTIVE_ROBOTS)
        self.robots = {}
        for r in ROBOTS:
            self.robots[r] = {
                'ns': f'/{r}',
                'pose': None,          # {'x', 'y', 'yaw', 't'}
                'odom': {'vx': 0.0, 'wz': 0.0, 't': 0.0},
                'trail': [],           # recent [(x, y), ...]
                'battery': None,       # 0..100 float
                'is_docked': None,     # bool
                'dispatch': {
                    'task': None,
                    'state': None,     # RUN | YIELD | DWELL | READY | SAFETY
                    'cell': None,      # current/waiting cell 'c,r'
                    'next_cell': None, # target cell 'c,r'
                },
                'localizer': {
                    'status': 'OFFLINE',
                    'c': None, 'eps_cm': None, 'on_wall': None,
                    'fixes': 0, 'gated': 0, 'skipped': 0, 'icp_fail': 0,
                    'nis_pct': None, 'lost_count': 0, 'last_update': 0.0,
                },
            }
        self.inspect_robot = None
        self.inspect_scan_pts = []  # [[x, y], ...] in map frame
        self.logs = collections.deque(maxlen=250)
        self.procs = {}  # key -> subprocess.Popen
        self.mode = 'IDLE'  # IDLE | LIVE_REAL | SIM_DRY_RUN
        self.sim_events = []  # parsed dry-run events for visualization
        self._log_file_pos = 0
        self._map_cache = None

    def add_log(self, source: str, level: str, text: str):
        with self.lock:
            self.logs.append({
                'ts': time.strftime('%H:%M:%S'),
                'src': source,
                'lvl': level,
                'msg': text.rstrip(),
            })

    def load_map_bundle(self) -> dict:
        with self.lock:
            if self._map_cache is not None:
                return self._map_cache

        with open(self.map_yaml, 'r', encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        pgm_path = meta['image']
        if not os.path.isabs(pgm_path):
            pgm_path = os.path.join(os.path.dirname(self.map_yaml), pgm_path)
        im = Image.open(pgm_path).convert('RGBA')
        arr = np.array(im)
        # Build both Dark (ISA-101 charcoal) and Light (clean SCADA white) PNGs for instant theme switching
        gray = arr[:, :, 0]
        unk = (gray > 100) & (gray < 230)
        free = gray >= 230
        occ = gray <= 100

        def encode_palette(c_unk, c_free, c_occ):
            rgba = np.zeros_like(arr)
            rgba[unk] = c_unk
            rgba[free] = c_free
            rgba[occ] = c_occ
            buf = io.BytesIO()
            Image.fromarray(rgba, mode='RGBA').save(buf, format='PNG')
            return 'data:image/png;base64,' + base64.b64encode(buf.getvalue()).decode('ascii')

        b64_dark = encode_palette([17, 18, 23, 255], [25, 28, 33, 255], [92, 100, 112, 255])
        b64_light = encode_palette([235, 238, 242, 255], [255, 255, 255, 255], [31, 41, 55, 255])

        with open(self.grid_yaml, 'r', encoding='utf-8') as f:
            grid = yaml.safe_load(f)

        bundle = {
            'map_name': os.path.splitext(os.path.basename(self.map_yaml))[0],
            'map_file': os.path.basename(self.map_yaml),
            'resolution': float(meta['resolution']),
            'origin': [float(v) for v in meta['origin']],
            'width': int(im.width),
            'height': int(im.height),
            'image_png_b64': b64_dark,
            'image_png_dark': b64_dark,
            'image_png_light': b64_light,
            'grid': grid,
        }
        with self.lock:
            self._map_cache = bundle
        return bundle

    def list_maps(self) -> list:
        files = sorted(glob.glob(os.path.join(MAPS_DIR, '*.yaml')))
        cur = os.path.basename(self.map_yaml)
        return [{'file': os.path.basename(f), 'active': os.path.basename(f) == cur} for f in files]

    def select_map(self, filename: str):
        safe = os.path.basename(filename)
        fp = os.path.join(MAPS_DIR, safe)
        if not os.path.isfile(fp):
            return False, f'Khong tim thay map: {safe}'
        # Auto-match grid YAML if available, otherwise keep current grid
        stem = os.path.splitext(safe)[0]
        cand_grid = os.path.join(CONFIG_DIR, f'grid_{stem.replace("kltn_arena_", "kltn_")}_4x4.yaml')
        with self.lock:
            self.map_yaml = fp
            if os.path.isfile(cand_grid):
                self.grid_yaml = cand_grid
            self._map_cache = None
        self.add_log('hmi', 'INFO', f'Da chuyen ban do: {safe}')
        return True, f'Da nap ban do: {safe}'

    def save_uploaded_map(self, yaml_name: str, yaml_b64: str, pgm_name: str, pgm_b64: str):
        sy = os.path.basename(yaml_name)
        sp = os.path.basename(pgm_name)
        if not sy.endswith('.yaml') or not (sp.endswith('.pgm') or sp.endswith('.png')):
            return False, 'Can chon dung 1 file .yaml va 1 file anh .pgm/.png'
        os.makedirs(MAPS_DIR, exist_ok=True)
        with open(os.path.join(MAPS_DIR, sp), 'wb') as f:
            f.write(base64.b64decode(pgm_b64))
        yaml_bytes = base64.b64decode(yaml_b64)
        # Ensure image field inside YAML points to the uploaded basename
        try:
            meta = yaml.safe_load(yaml_bytes.decode('utf-8'))
            meta['image'] = sp
            with open(os.path.join(MAPS_DIR, sy), 'w', encoding='utf-8') as f:
                yaml.safe_dump(meta, f, sort_keys=False)
        except Exception as e:
            return False, f'File YAML khong hop le: {e}'
        return self.select_map(sy)

    def check_external_procs(self) -> dict:
        """Detect running ROS processes (both HMI-spawned and external terminals)."""
        def pgrep_count(pattern: str) -> int:
            try:
                out = subprocess.check_output(['pgrep', '-f', pattern], stderr=subprocess.DEVNULL)
                return len(out.decode().strip().splitlines())
            except (subprocess.CalledProcessError, FileNotFoundError):
                return 0

        tb_status = {}
        for r in ROBOTS:
            # Matches zenoh bridge or tb_all.sh for robotN
            tb_status[r] = (pgrep_count(f'tb_all\\.sh.*{r}') > 0) or (pgrep_count(f'zenoh.*{r}') > 0)

        with self.lock:
            loc_running = (
                ('localizers' in self.procs and self.procs['localizers'].poll() is None)
                or pgrep_count('tb4_localizer') > 0
            )
            disp_running = (
                ('dispatcher' in self.procs and self.procs['dispatcher'].poll() is None)
                or pgrep_count('central_dispatcher\\.py') > 0
            )
            sim_running = ('sim' in self.procs and self.procs['sim'].poll() is None)

        return {
            'tb': tb_status,
            'localizers': loc_running,
            'dispatcher': disp_running,
            'sim': sim_running,
        }

    def poll_localizer_log(self):
        """Parse new lines from live_v4_localizers.log without blocking."""
        if not os.path.exists(LIVE_LOC_LOG):
            return
        try:
            sz = os.path.getsize(LIVE_LOC_LOG)
            if sz < self._log_file_pos:
                self._log_file_pos = 0
            with open(LIVE_LOC_LOG, 'r', encoding='utf-8', errors='replace') as f:
                f.seek(self._log_file_pos)
                new_lines = f.readlines()
                self._log_file_pos = f.tell()
        except OSError:
            return

        now = time.time()
        with self.lock:
            for line in new_lines:
                m = LOC_STAT_RE.search(line)
                if m:
                    r, _pose, c, eps, ow, fix, g, sk, icp, nis = m.groups()
                    if r in self.robots:
                        loc = self.robots[r]['localizer']
                        loc.update({
                            'status': 'LOCKED',
                            'c': float(c),
                            'eps_cm': float(eps),
                            'on_wall': int(ow),
                            'fixes': int(fix),
                            'gated': int(g),
                            'skipped': int(sk),
                            'icp_fail': int(icp),
                            'nis_pct': int(nis),
                            'last_update': now,
                        })
                    continue
                mg = LOC_GS_RE.search(line)
                if mg:
                    r, kind, _pose, ow, score, _rival, outcome = mg.groups()
                    if r in self.robots:
                        loc = self.robots[r]['localizer']
                        if 'lost' in kind:
                            loc['lost_count'] += 1
                        loc['status'] = 'LOCKED' if 'accepted' in outcome or 'kept' in outcome else 'SEARCHING'
                        loc['on_wall'] = int(ow)
                        loc['last_update'] = now
                    lvl = 'WARN' if 'refused' in outcome or 'lost' in kind else 'INFO'
                    self.logs.append({
                        'ts': time.strftime('%H:%M:%S'),
                        'src': f'{r}.loc',
                        'lvl': lvl,
                        'msg': f'global search ({kind}): on-wall {ow}% score {score} -> {outcome}',
                    })

    def parse_dispatcher_line(self, txt: str):
        with self.lock:
            m = DISP_ASSIGN_RE.search(txt)
            if m:
                r, tid = m.groups()
                if r in self.robots:
                    self.robots[r]['dispatch'].update({'task': tid, 'state': 'RUN'})
                return
            m = DISP_EDGE_RE.search(txt)
            if m:
                r, c1, r1, c2, r2, tid = m.groups()
                if r in self.robots:
                    self.robots[r]['dispatch'].update({
                        'task': tid, 'state': 'RUN', 'cell': f'{c1},{r1}', 'next_cell': f'{c2},{r2}'
                    })
                return
            m = DISP_WAIT_RE.search(txt)
            if m:
                r, c, row = m.groups()
                if r in self.robots:
                    self.robots[r]['dispatch'].update({'state': 'YIELD', 'cell': f'{c},{row}', 'next_cell': f'{c},{row}'})
                return
            m = DISP_DWELL_RE.search(txt)
            if m:
                r, _kind, c, row = m.groups()
                if r in self.robots:
                    self.robots[r]['dispatch'].update({'state': 'DWELL', 'cell': f'{c},{row}', 'next_cell': None})
                return
            m = DISP_HOME_RE.search(txt)
            if m:
                r = m.group(1)
                if r in self.robots:
                    if 'ALIGNED HOME' in txt:
                        self.robots[r]['dispatch'].update({'task': 'Home', 'state': 'READY', 'next_cell': None})
                    else:
                        self.robots[r]['dispatch'].update({'task': 'Home', 'state': 'RUN'})
                return
            m = DISP_SAFETY_RE.search(txt)
            if m:
                r = m.group(1)
                if r in self.robots:
                    self.robots[r]['dispatch']['state'] = 'YIELD'

    def snapshot(self) -> dict:
        self.poll_localizer_log()
        proc_state = self.check_external_procs()
        now = time.time()
        with self.lock:
            robots_out = {}
            for r, st in self.robots.items():
                pose = st['pose']
                pose_age = round(now - pose['t'], 2) if pose else None
                loc = dict(st['localizer'])
                if not proc_state['localizers'] and (now - loc['last_update'] > 15.0):
                    loc['status'] = 'OFFLINE'
                robots_out[r] = {
                    'ns': st['ns'],
                    'pose': pose,
                    'pose_age_s': pose_age,
                    'odom': st['odom'],
                    'trail': st['trail'][-120:],
                    'battery': st['battery'],
                    'is_docked': st['is_docked'],
                    'localizer': loc,
                    'dispatch': dict(st['dispatch']),
                }
            return {
                'ts': now,
                'mode': self.mode,
                'has_ros': HAS_ROS,
                'active_robots': list(self.active_robots),
                'map_file': os.path.basename(self.map_yaml),
                'procs': proc_state,
                'robots': robots_out,
                'inspect_robot': self.inspect_robot,
                'inspect_scan_pts': self.inspect_scan_pts,
                'logs': list(self.logs)[-80:],
            }


class RosBridgeWorker:
    """Background rclpy node: subscribes to /pose, /battery_state, /dock_status + on-demand /scan."""

    def __init__(self, store: FleetStateStore):
        self.store = store
        self.node = None
        self.scan_sub = None
        self.cmd_pubs = {}
        self._stop = threading.Event()
        self._thread = None

    def start(self):
        if not HAS_ROS:
            self.store.add_log('ros', 'WARN', 'rclpy khong kha dung — chay che do Offline/Replay.')
            return
        self._thread = threading.Thread(target=self._run, daemon=True)
        self._thread.start()

    def _run(self):
        rclpy.init()
        self.node = Node('fleet_hmi_monitor')
        pose_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        for r in ROBOTS:
            self.node.create_subscription(
                PoseWithCovarianceStamped, f'/{r}/{POSE_TOPIC}',
                lambda msg, r=r: self._on_pose(r, msg), pose_qos
            )
            self.node.create_subscription(
                Odometry, f'/{r}/odom',
                lambda msg, r=r: self._on_odom(r, msg), qos_profile_sensor_data
            )
            self.node.create_subscription(
                BatteryState, f'/{r}/battery_state',
                lambda msg, r=r: self._on_battery(r, msg), qos_profile_sensor_data
            )
            if HAS_DOCK_MSG:
                self.node.create_subscription(
                    DockStatus, f'/{r}/dock_status',
                    lambda msg, r=r: self._on_dock(r, msg), qos_profile_sensor_data
                )
            self.cmd_pubs[r] = self.node.create_publisher(TwistStamped, f'/{r}/cmd_vel', 10)

        self.store.add_log('ros', 'INFO', f'HMI ROS 2 node khoi dong (lang nghe /robot1..5 /{POSE_TOPIC}, /odom, /battery, /dock).')
        last_inspect = None
        while not self._stop.is_set() and rclpy.ok():
            rclpy.spin_once(self.node, timeout_sec=0.05)
            with self.store.lock:
                want = self.store.inspect_robot
            if want != last_inspect:
                if self.scan_sub is not None:
                    self.node.destroy_subscription(self.scan_sub)
                    self.scan_sub = None
                with self.store.lock:
                    self.store.inspect_scan_pts = []
                if want in ROBOTS:
                    self.scan_sub = self.node.create_subscription(
                        LaserScan, f'/{want}/scan',
                        lambda msg, r=want: self._on_scan(r, msg), qos_profile_sensor_data
                    )
                    self.store.add_log('ros', 'INFO', f'Bat On-Demand LiDAR Inspect cho /{want}/scan')
                last_inspect = want

        self.node.destroy_node()
        rclpy.shutdown()

    def _on_pose(self, r: str, msg: PoseWithCovarianceStamped):
        p = msg.pose.pose.position
        yaw = quat_to_yaw(msg.pose.pose.orientation)
        now = time.time()
        with self.store.lock:
            st = self.store.robots[r]
            st['pose'] = {'x': round(float(p.x), 3), 'y': round(float(p.y), 3), 'yaw': round(yaw, 4), 't': now}
            if not st['trail'] or math.hypot(p.x - st['trail'][-1][0], p.y - st['trail'][-1][1]) >= 0.08:
                st['trail'].append([round(float(p.x), 3), round(float(p.y), 3)])
                if len(st['trail']) > 250:
                    st['trail'] = st['trail'][-250:]

    def _on_odom(self, r: str, msg: Odometry):
        with self.store.lock:
            self.store.robots[r]['odom'] = {
                'vx': round(float(msg.twist.twist.linear.x), 3),
                'wz': round(float(msg.twist.twist.angular.z), 3),
                't': time.time(),
            }

    def _on_battery(self, r: str, msg: BatteryState):
        pct = float(msg.percentage)
        if pct <= 1.05:
            pct *= 100.0
        with self.store.lock:
            self.store.robots[r]['battery'] = round(pct, 1)

    def _on_dock(self, r: str, msg):
        with self.store.lock:
            self.store.robots[r]['is_docked'] = bool(msg.is_docked)

    def _on_scan(self, r: str, msg: LaserScan):
        with self.store.lock:
            pose = self.store.robots[r]['pose']
        if not pose:
            return
        # Transform RPLiDAR scan (laser_offset = [-0.04, 0, +pi/2]) into map frame, downsampled 2x for 60 FPS
        ranges = np.asarray(msg.ranges, dtype=float)
        angles = msg.angle_min + msg.angle_increment * np.arange(len(ranges))
        valid = np.isfinite(ranges) & (ranges > 0.15) & (ranges < 9.0)
        ranges = ranges[valid][::2]
        angles = angles[valid][::2]
        # In base_link: rplidar is at (-0.04, 0) rotated +pi/2
        lx = -0.04 + ranges * np.cos(angles + math.pi / 2.0)
        ly = ranges * np.sin(angles + math.pi / 2.0)
        cy, sy = math.cos(pose['yaw']), math.sin(pose['yaw'])
        mx = pose['x'] + cy * lx - sy * ly
        my = pose['y'] + sy * lx + cy * ly
        pts = [[round(float(x), 2), round(float(y), 2)] for x, y in zip(mx, my)]
        with self.store.lock:
            self.store.inspect_scan_pts = pts

    def publish_estop_burst(self):
        if not HAS_ROS or self.node is None or not rclpy.ok():
            return
        msg = TwistStamped()
        msg.header.frame_id = 'base_link'
        for _ in range(10):
            try:
                now_ros = self.node.get_clock().now().to_msg()
                msg.header.stamp = now_ros
                for pub in self.cmd_pubs.values():
                    pub.publish(msg)
            except Exception:
                break
            time.sleep(0.03)

    def stop(self):
        self._stop.set()


class ProcessController:
    """Safe subprocess orchestration for tb bridges, V4 localizers, real dispatcher, and dry-run sim."""

    def __init__(self, store: FleetStateStore, ros_worker: RosBridgeWorker):
        self.store = store
        self.ros_worker = ros_worker

    def _spawn(self, key: str, cmd: list, log_src: str, extra_env: dict = None):
        with self.store.lock:
            old = self.store.procs.get(key)
            if old is not None and old.poll() is None:
                return False, f'{key} dang chay san.'
        env = ros_env()
        if extra_env:
            env.update(extra_env)
        proc = subprocess.Popen(
            cmd,
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            bufsize=1,
            env=env,
            preexec_fn=os.setsid,
        )
        with self.store.lock:
            self.store.procs[key] = proc

        def reader():
            assert proc.stdout is not None
            for line in proc.stdout:
                txt = line.strip()
                if txt:
                    if key in ('dispatcher', 'sim'):
                        self.store.parse_dispatcher_line(txt)
                    lvl = 'WARN' if ('WARN' in txt or 'ERROR' in txt or 'FAIL' in txt) else 'INFO'
                    self.store.add_log(log_src, lvl, txt)
            rc = proc.wait()
            self.store.add_log(log_src, 'INFO', f'Tien trinh {key} ket thuc (exit={rc}).')
            with self.store.lock:
                if key in ('dispatcher', 'sim') and self.store.mode != 'IDLE':
                    self.store.mode = 'IDLE'

        threading.Thread(target=reader, daemon=True).start()
        return True, f'Da khoi chay {key} (PID {proc.pid}).'

    def _kill(self, key: str, fallback_pkill: str = None):
        killed = False
        with self.store.lock:
            proc = self.store.procs.pop(key, None)
        if proc is not None and proc.poll() is None:
            try:
                os.killpg(os.getpgid(proc.pid), signal.SIGTERM)
                killed = True
            except ProcessLookupError:
                pass
        if fallback_pkill:
            subprocess.run(['pkill', '-f', fallback_pkill], stderr=subprocess.DEVNULL)
            killed = True
        return killed

    def start_tb(self, robot: str):
        if robot == 'all':
            msgs = []
            with self.store.lock:
                targets = list(self.store.active_robots)
            for r in targets:
                ok, m = self.start_tb(r)
                msgs.append(m)
            return True, ' | '.join(msgs)
        if robot not in ROBOTS:
            return False, f'Robot khong hop le: {robot}'
        ext = self.store.check_external_procs()
        if ext['tb'].get(robot):
            return True, f'Cau Zenoh {robot} da chay san.'
        cmd = ['bash', '-lc', f'source /opt/ros/jazzy/setup.bash && bash "{TB_SCRIPT}" {robot}']
        return self._spawn(f'tb_{robot}', cmd, f'tb.{robot}')

    def stop_tb(self, robot: str):
        targets = ROBOTS if robot == 'all' else [robot]
        for r in targets:
            self._kill(f'tb_{r}', fallback_pkill=f'tb_all\\.sh.*{r}')
            subprocess.run(['pkill', '-f', f'zenoh.*{r}'], stderr=subprocess.DEVNULL)
            with self.store.lock:
                if r in self.store.robots:
                    self.store.robots[r]['pose'] = None
                    self.store.robots[r]['trail'].clear()
        self.store.add_log('hmi', 'INFO', f'Da dung cau Zenoh: {robot}')
        return True, f'Da dung cau Zenoh: {robot}'

    def start_localizers(self):
        ext = self.store.check_external_procs()
        if ext['localizers']:
            return True, 'V4 Localizers dang chay san.'
        script = os.path.join(SCRIPTS_DIR, 'run_v4_localizers.sh')
        with self.store.lock:
            extra = {
                'MAP_YAML': self.store.map_yaml,
                'ROBOTS': ' '.join(self.store.active_robots),
            }
        ok, msg = self._spawn('localizers', ['bash', script], 'v4.loc', extra_env=extra)
        return ok, msg

    def stop_localizers(self):
        self._kill('localizers', fallback_pkill='tb4_localizer')
        with self.store.lock:
            for st in self.store.robots.values():
                st['pose'] = None
                st['trail'].clear()
        self.store.add_log('hmi', 'INFO', 'Da dung V4 Localizers.')
        return True, 'Da dung V4 Localizers.'

    def start_real_fleet(self):
        ext = self.store.check_external_procs()
        if ext['dispatcher']:
            return False, 'Dispatcher dang chay.'
        if not ext['localizers']:
            return False, 'Can bat V4 Localizers va khoa khop truoc khi chay doi xe that!'
        script = os.path.join(SCRIPTS_DIR, 'run_v4_fleet.sh')
        with self.store.lock:
            self.store.mode = 'LIVE_REAL'
            robots_arg = ','.join(self.store.active_robots)
            grid_arg = self.store.grid_yaml
            for st in self.store.robots.values():
                st['trail'].clear()
                st['dispatch'] = {'task': None, 'state': None, 'cell': None, 'next_cell': None}
        return self._spawn(
            'dispatcher',
            ['bash', script, '--grid-config', grid_arg, '--robots', robots_arg],
            'v4.fleet',
        )

    def stop_fleet(self):
        self._kill('dispatcher', fallback_pkill='central_dispatcher\\.py')
        self._kill('sim')
        with self.store.lock:
            self.store.mode = 'IDLE'
        self.store.add_log('hmi', 'WARN', 'Da dung Dispatcher / Simulation.')
        return True, 'Da dung Dispatcher / Simulation.'

    def start_sim_dry_run(self):
        ext = self.store.check_external_procs()
        if ext['dispatcher'] or ext['sim']:
            return False, 'Dang co tien trinh dieu phoi/mo phong chay.'
        with self.store.lock:
            robots_arg = ','.join(self.store.active_robots)
            grid_arg = self.store.grid_yaml
            self.store.mode = 'SIM_DRY_RUN'
        cmd = [
            'bash', '-lc',
            f'source /opt/ros/jazzy/setup.bash && python3 "{os.path.join(SCRIPTS_DIR, "central_dispatcher.py")}" '
            f'--direct --directed --grid-config "{grid_arg}" --robots "{robots_arg}" '
            f'--service-time 2.0 --deadlock-timeout 15.0 --early-release 0.70 --dry-run'
        ]
        return self._spawn('sim', cmd, 'sim.dryrun')

    def estop_all(self):
        self._kill('dispatcher', fallback_pkill='central_dispatcher\\.py')
        self._kill('sim')
        self.ros_worker.publish_estop_burst()
        with self.store.lock:
            self.store.mode = 'IDLE'
        self.store.add_log('ESTOP', 'WARN', 'KICH HOAT E-STOP: Da dung dispatcher + gui cmd_vel=0 toi robot1..3!')
        return True, 'E-STOP HOAN TAT: Da dung khan cap ca 3 robot!'


def list_csv_summaries() -> list:
    files = sorted(glob.glob(os.path.join(LOGS_DIR, 'fleet_dispatcher_*.csv')), reverse=True)
    out = []
    for fp in files:
        bn = os.path.basename(fp)
        try:
            with open(fp, 'r', encoding='utf-8') as f:
                rows = list(csv.DictReader(f))
            if not rows:
                continue
            ok = sum(1 for r in rows if r.get('status') == 'OK')
            dist = sum(float(r.get('d_grid_m', 0)) for r in rows)
            wait = sum(float(r.get('wait_lock_s', 0)) for r in rows)
            ctes = [float(r.get('cte_mean_m', 0)) * 100.0 for r in rows]
            out.append({
                'file': bn,
                'has_traj': os.path.isfile(os.path.join(LOGS_DIR, bn.replace('fleet_dispatcher_', 'fleet_traj_'))),
                'mode': rows[0].get('mode', 'unknown'),
                'ok': ok,
                'total': len(rows),
                'dist_m': round(dist, 2),
                'wait_s': round(wait, 1),
                'cte_mean_cm': round(float(np.mean(ctes)), 2),
                'cte_max_cm': round(float(np.max(ctes)), 2),
            })
        except Exception:
            continue
    return out


def read_csv_detail(filename: str) -> dict:
    safe_name = os.path.basename(filename)
    fp = os.path.join(LOGS_DIR, safe_name)
    if not os.path.isfile(fp):
        return {'error': 'Khong tim thay file CSV'}
    with open(fp, 'r', encoding='utf-8') as f:
        rows = list(csv.DictReader(f))
    # If matching 10 Hz real pose+odom trajectory file exists, include it!
    traj_name = safe_name.replace('fleet_dispatcher_', 'fleet_traj_')
    traj_fp = os.path.join(LOGS_DIR, traj_name)
    traj = []
    if os.path.isfile(traj_fp):
        with open(traj_fp, 'r', encoding='utf-8') as tf:
            for r in csv.DictReader(tf):
                traj.append({
                    't': float(r['t_rel_s']),
                    'robot': r['robot_ns'].lstrip('/'),
                    'x': float(r['x']),
                    'y': float(r['y']),
                    'yaw': float(r['yaw']),
                    'v': float(r['v_lin']),
                    'w': float(r['w_ang']),
                    'state': r['state'],
                    'task': r['task_id'],
                })
    return {'file': safe_name, 'rows': rows, 'has_traj': len(traj) > 0, 'traj': traj}


def make_handler(store: FleetStateStore, ctrl: ProcessController):
    class HmiHandler(BaseHTTPRequestHandler):
        def log_message(self, fmt, *args):
            pass  # keep terminal clean

        def _send_json(self, obj, code=HTTPStatus.OK):
            raw = json.dumps(obj, ensure_ascii=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json; charset=utf-8')
            self.send_header('Content-Length', str(len(raw)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(raw)

        def _read_json_body(self) -> dict:
            length = int(self.headers.get('Content-Length', '0'))
            if length <= 0:
                return {}
            return json.loads(self.rfile.read(length).decode('utf-8'))

        def do_GET(self):
            parsed = urlparse(self.path)
            path = parsed.path

            if path in ('/', '/index.html', '/manifest.json', '/icon.svg'):
                fname = 'index.html' if path in ('/', '/index.html') else path.lstrip('/')
                ctype = (
                    'text/html; charset=utf-8' if fname.endswith('.html')
                    else 'application/manifest+json' if fname.endswith('.json')
                    else 'image/svg+xml'
                )
                fp = os.path.join(STATIC_DIR, fname)
                with open(fp, 'rb') as f:
                    data = f.read()
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', ctype)
                self.send_header('Content-Length', str(len(data)))
                self.end_headers()
                self.wfile.write(data)
                return

            if path == '/api/map_bundle':
                self._send_json(store.load_map_bundle())
                return

            if path == '/api/maps':
                self._send_json({'maps': store.list_maps()})
                return

            if path == '/api/state':
                self._send_json(store.snapshot())
                return

            if path == '/api/csv_list':
                self._send_json({'files': list_csv_summaries()})
                return

            if path == '/api/csv_detail':
                qs = parse_qs(parsed.query)
                fn = qs.get('file', [''])[0]
                self._send_json(read_csv_detail(fn))
                return

            if path == '/api/stream':
                self.send_response(HTTPStatus.OK)
                self.send_header('Content-Type', 'text/event-stream')
                self.send_header('Cache-Control', 'no-cache')
                self.send_header('Connection', 'keep-alive')
                self.end_headers()
                try:
                    while True:
                        snap = store.snapshot()
                        payload = f"data: {json.dumps(snap, ensure_ascii=False)}\n\n".encode('utf-8')
                        self.wfile.write(payload)
                        self.wfile.flush()
                        time.sleep(0.12)  # ~8.3 Hz live telemetry
                except (BrokenPipeError, ConnectionResetError):
                    return

            self.send_error(HTTPStatus.NOT_FOUND)

        def do_POST(self):
            path = urlparse(self.path).path
            try:
                body = self._read_json_body()
            except Exception as e:
                self._send_json({'ok': False, 'msg': f'JSON loi: {e}'}, HTTPStatus.BAD_REQUEST)
                return

            if path == '/api/tb/start':
                ok, msg = ctrl.start_tb(body.get('robot', 'all'))
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/tb/stop':
                ok, msg = ctrl.stop_tb(body.get('robot', 'all'))
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/localizers/start':
                ok, msg = ctrl.start_localizers()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/localizers/stop':
                ok, msg = ctrl.stop_localizers()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/fleet/start':
                ok, msg = ctrl.start_real_fleet()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/fleet/stop':
                ok, msg = ctrl.stop_fleet()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/sim/start':
                ok, msg = ctrl.start_sim_dry_run()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/estop':
                ok, msg = ctrl.estop_all()
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/inspect_scan':
                target = body.get('robot')
                with store.lock:
                    store.inspect_robot = target if target in ROBOTS else None
                self._send_json({'ok': True, 'inspect_robot': store.inspect_robot})
            elif path == '/api/map/select':
                ok, msg = store.select_map(body.get('map_file', ''))
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/map/upload':
                ok, msg = store.save_uploaded_map(
                    body.get('yaml_name', ''), body.get('yaml_b64', ''),
                    body.get('pgm_name', ''), body.get('pgm_b64', ''),
                )
                self._send_json({'ok': ok, 'msg': msg})
            elif path == '/api/fleet/roster':
                req_list = body.get('robots')
                if isinstance(req_list, list):
                    valid = [r for r in ROBOTS if r in req_list]
                    if not valid:
                        self._send_json({'ok': False, 'msg': 'Can chon it nhat 1 robot!'})
                        return
                    with store.lock:
                        store.active_robots = valid
                else:
                    cnt = int(body.get('count', 3))
                    with store.lock:
                        store.active_robots = ROBOTS[:5] if cnt >= 5 else ROBOTS[:3]
                self._send_json({
                    'ok': True,
                    'active_robots': store.active_robots,
                    'msg': 'Da chon: ' + ', '.join(r.replace('robot', 'R') for r in store.active_robots),
                })
            elif path == '/api/clear_trails':
                with store.lock:
                    for st in store.robots.values():
                        st['trail'].clear()
                self._send_json({'ok': True, 'msg': 'Da xoa vet quy dao.'})
            else:
                self.send_error(HTTPStatus.NOT_FOUND)

    return HmiHandler


def main():
    p = argparse.ArgumentParser(description='V4 Multi-Robot Fleet HMI Server')
    p.add_argument('--host', default='0.0.0.0')
    p.add_argument('--port', type=int, default=8080)
    p.add_argument('--map-yaml', default=DEFAULT_MAP_YAML)
    p.add_argument('--grid-yaml', default=DEFAULT_GRID_YAML)
    args = p.parse_args()

    store = FleetStateStore(args.map_yaml, args.grid_yaml)
    ros_worker = RosBridgeWorker(store)
    ctrl = ProcessController(store, ros_worker)
    ros_worker.start()

    server = ThreadingHTTPServer((args.host, args.port), make_handler(store, ctrl))
    server.daemon_threads = True
    print(f'[HMI] V4 Fleet HMI Server dang chay tai http://localhost:{args.port} (map={os.path.basename(args.map_yaml)})', flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print('\n[HMI] Dang tat server...', flush=True)
    finally:
        ros_worker.stop()
        server.server_close()


if __name__ == '__main__':
    main()
