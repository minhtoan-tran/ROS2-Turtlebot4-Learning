#!/usr/bin/env python3
"""
Cong cu do hieu chinh LiDAR (range_correction = [0.0, b, c]) theo mach gach 60x60cm
va chan doan dong ho /odom vs /scan + xung dot publisher /pose cho TurtleBot 4.

Cach dung:
  1) Kiem tra nhanh dong ho & xung dot /pose (5 giay):
       python3 ~/New_Era/ROS2-Learning/scripts/calib_lidar.py --ns /robot2 --mode clock

  2) Do range_correction theo mach gach 60cm (khong can thuoc day):
       python3 ~/New_Era/ROS2-Learning/scripts/calib_lidar.py --ns /robot2 --mode tile --wall-offset 0.60
     (Neu vien gach sat chan tuong bi cat ngan hon 60cm, vd 42cm, truyen --wall-offset 0.42)
"""
import argparse
import math
import time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan

# Trong khung rplidar_link cua TurtleBot 4 Standard (yaw=+pi/2 so voi base_link),
# huong thang phia truoc mui xe la -pi/2 (-90 deg).
AHEAD_RAD = -math.pi / 2.0


class LidarCalibNode(Node):
    def __init__(self, ns: str):
        super().__init__('tb4_lidar_calib')
        self.ns = ns.rstrip('/')
        self.scan_buf = []
        self.recording = False
        self.odom_stamps = []
        self.scan_stamps = []

        self.create_subscription(
            LaserScan, f'{self.ns}/scan', self._on_scan, qos_profile_sensor_data
        )
        self.create_subscription(
            Odometry, f'{self.ns}/odom', self._on_odom, qos_profile_sensor_data
        )

    def _on_odom(self, msg: Odometry):
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if st > 0:
            self.odom_stamps.append((time.time(), st))

    def _on_scan(self, msg: LaserScan):
        st = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        if st > 0:
            self.scan_stamps.append((time.time(), st))
        if not self.recording:
            return
        r = np.asarray(msg.ranges, dtype=float)
        a = msg.angle_min + msg.angle_increment * np.arange(len(r))
        off = np.abs(np.angle(np.exp(1j * (a - AHEAD_RAD))))
        valid = r[(off < math.radians(3.0)) & np.isfinite(r) & (r > 0.15) & (r < 12.0)]
        cone15 = r[(off < math.radians(15.0)) & np.isfinite(r) & (r > 0.15) & (r < 12.0)]
        if len(valid) > 0:
            self.scan_buf.append(float(np.median(valid)))
            if len(cone15) > 0 and hasattr(self, 'min15_buf'):
                self.min15_buf.append(float(np.percentile(cone15, 5)))

    def measure_ahead(self, n_scans: int = 25, timeout_s: float = 8.0):
        self.scan_buf.clear()
        self.min15_buf = []
        self.recording = True
        t0 = time.time()
        while len(self.scan_buf) < n_scans and (time.time() - t0) < timeout_s:
            rclpy.spin_once(self, timeout_sec=0.05)
        self.recording = False
        if not self.scan_buf:
            return None, None, None, 0
        arr = np.asarray(self.scan_buf, dtype=float)
        min15 = float(np.median(self.min15_buf)) if self.min15_buf else float(np.median(arr))
        return float(np.median(arr)), float(np.std(arr)), min15, len(arr)

    def check_clock_and_pose(self, duration_s: float = 4.0):
        self.odom_stamps.clear()
        self.scan_stamps.clear()
        t0 = time.time()
        while (time.time() - t0) < duration_s:
            rclpy.spin_once(self, timeout_sec=0.05)

        pose_pubs = self.count_publishers(f'{self.ns}/pose')
        print('=' * 72)
        print(f'CHAN DOAN {self.ns} (trong {duration_s:.1f}s)')
        print(f'  Publisher tren {self.ns}/pose : {pose_pubs} '
              + ('[CANH BAO: da co service/localizer dang chay!]' if pose_pubs > 0 else '[Trong - an toan]'))
        print(f'  Mau thu duoc: odom={len(self.odom_stamps)} (~{len(self.odom_stamps)/duration_s:.1f} Hz), '
              f'scan={len(self.scan_stamps)} (~{len(self.scan_stamps)/duration_s:.1f} Hz)')

        if self.odom_stamps and self.scan_stamps:
            # So sanh cac cap stamp gan nhat theo thoi gian nhan tren laptop
            diffs_ms = []
            for rx_s, st_s in self.scan_stamps:
                closest_o = min(self.odom_stamps, key=lambda x: abs(x[0] - rx_s))
                if abs(closest_o[0] - rx_s) < 0.10:
                    diffs_ms.append((closest_o[1] - st_s) * 1000.0)
            if diffs_ms:
                med = float(np.median(diffs_ms))
                mx = float(np.max(np.abs(diffs_ms)))
                status = 'OK (gom ca chenh lech truyen tai scan/odom)' if abs(med) < 150.0 else 'CANH BAO LECH DONG HO NTP!'
                print(f'  stamp(odom) - stamp(scan): median={med:+.1f} ms | max_abs={mx:.1f} ms -> {status}')
            lat_o = (self.odom_stamps[-1][0] - self.odom_stamps[-1][1]) * 1000.0
            lat_s = (self.scan_stamps[-1][0] - self.scan_stamps[-1][1]) * 1000.0
            print(f'  (Tham khao) laptop_time - stamp: odom={lat_o:+.1f} ms | scan={lat_s:+.1f} ms')
        else:
            print('  [LOI] Khong nhan du /odom hoac /scan -> kiem tra tb & undock robot!')
        print('=' * 72)


def run_tile_calibration(node: LidarCalibNode, tile_size: float, wall_offset: float):
    print('=' * 72)
    print(f'DO RANGE_CORRECTION CHO {node.ns} THEO MACH GACH ({tile_size*100:.0f}x{tile_size*100:.0f} cm)')
    print(f'  Phan gach cat sat chan tuong (wall_offset): {wall_offset:.3f} m')
    print('  Cong thuc: r_true = wall_offset + n_vien_nguyen * tile_size')
    print('  Huong dan:')
    print('   - Can DUNG TAM TRUC QUAY CUC LIDAR (khong phai tam than xe!) trung mach gach.')
    print('   - Dat mui xe vuong goc tuong phang (khong kinh).')
    print('   - Nhap so vien gach NGUYEN (vd: 2, 4, 6, 8, 10) hoac nhap met kem "m" (vd: 2.0m).')
    print('   - Go "done" sau khi do >= 3 moc (khuyen nghi 5 moc tu 1m den 6m).')
    print('=' * 72)

    pairs = []  # (r_lidar, r_true)
    while True:
        raw = input(f'\n[Moc #{len(pairs)+1}] Nhap so vien nguyen (vd 2, 4, 6, 8, 10) hoac "done": ').strip().lower()
        if raw in ('done', 'q', 'quit', ''):
            if len(pairs) >= 3:
                break
            print('  Can it nhat 3 moc de khop (b, c). Tiep tuc do hoac Ctrl+C de huy.')
            continue
        try:
            if raw.endswith('m'):
                r_true = float(raw[:-1])
                formula = f'{r_true:.3f} m (nhap truc tiep)'
            else:
                n_tiles = float(raw)
                r_true = wall_offset + n_tiles * tile_size
                formula = f'{wall_offset:.3f} + {n_tiles:g} x {tile_size:.3f} = {r_true:.3f} m'
        except ValueError:
            print('  Gia tri khong hop le, thu lai (vd: 2 hoac 1.2m).')
            continue

        print(f'  -> Dang doc 25 scan (+/-3 deg) tai moc r_true = {formula} ...')
        med, std, min15, cnt = node.measure_ahead(n_scans=25)
        if med is None:
            print('  [LOI] Khong nhan duoc tia LiDAR hop le! Kiem tra /scan va vat chan.')
            continue
        err_cm = (med - r_true) * 100.0
        pct = (med - r_true) / r_true * 100.0
        skew_cm = (med - min15) * 100.0
        print(f'  -> Ket qua ({cnt} scans): r_lidar = {med:.4f} m (std={std*100:.2f} cm, min_15deg={min15:.4f} m) | '
              f'sai so tho = {err_cm:+.2f} cm ({pct:+.2f}%)')
        if skew_cm > 1.5:
            print(f'  [CANH BAO] Mui xe co the dang xoay cheo so voi tuong (r_ahead lon hon min +/-15deg {skew_cm:.1f} cm)!')
        if std > 0.02:
            print('  [CANH BAO] std > 2 cm (co the bi rung hoac ban trung canh/nguoi), can nhac do lai.')
        ok = input('  Giu moc nay? [Enter=Co / n=Bo]: ').strip().lower()
        if ok != 'n':
            pairs.append((med, r_true))

    lidar = np.array([p[0] for p in pairs], dtype=float)
    truth = np.array([p[1] for p in pairs], dtype=float)
    # Khop r_true = b*r + c*r^2 (a = 0.0, giong docs/02_mapping.md §1)
    A = np.stack([lidar, lidar ** 2], axis=1)
    b, c = np.linalg.lstsq(A, truth, rcond=None)[0]

    print('\n' + '=' * 72)
    print(f'KET QUA HIEU CHINH CHO {node.ns}:')
    print(f"  range_correction:='[0.0, {b:.5f}, {c:.6f}]'")
    print('-' * 72)
    print(f"  {'r_true (m)':10s} | {'r_lidar (m)':11s} | {'Err truoc':10s} | {'r_corr (m)':10s} | {'Err sau':10s}")
    for rl, rt in pairs:
        rc = b * rl + c * (rl ** 2)
        print(f'  {rt:10.3f} | {rl:11.4f} | {(rl-rt)*100:+8.2f} cm | {rc:10.4f} | {(rc-rt)*100:+8.2f} cm')
    max_raw_5m = abs((np.interp(5.0, truth, lidar) - 5.0) * 100.0) if truth.max() >= 4.5 else float(np.max(np.abs(lidar - truth)) * 100.0)
    print('-' * 72)
    print('  Danh gia theo docs/02_mapping.md §1: '
          + ('LiDAR tho tot (<10 cm), co the dung de quet map.' if max_raw_5m < 10.0
             else 'Sai so tho >= 10 cm, nen chon xe khac chuan hon de quet map!'))
    print('=' * 72)


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', type=str, required=True, help='Namespace robot (vd: /robot1, /robot2, /robot3)')
    p.add_argument('--mode', type=str, choices=['tile', 'clock'], default='tile')
    p.add_argument('--tile-size', type=float, default=0.60, help='Kich thuoc 1 vien gach (m, mac dinh 0.60)')
    p.add_argument('--wall-offset', type=float, default=0.0, help='Phan gach cat sat chan tuong truoc vien nguyen #1 (m, mac dinh 0.0)')
    args = p.parse_args()

    rclpy.init()
    node = LidarCalibNode(args.ns)
    try:
        if args.mode == 'clock':
            node.check_clock_and_pose(duration_s=4.0)
        else:
            node.check_clock_and_pose(duration_s=2.0)
            run_tile_calibration(node, tile_size=args.tile_size, wall_offset=args.wall_offset)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
