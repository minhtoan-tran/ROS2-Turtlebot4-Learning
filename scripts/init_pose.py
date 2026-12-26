#!/usr/bin/env python3
"""
Gui initialpose cho AMCL va (tuy chon) tu dong xoay cham tai cho (--auto-spin)
de dam may hat AMCL tu hoi tu ngay ca khi dat robot lech vi tri/huong nhieu.

Vi du:
  # 1. Dat kha chuan (chi dung nomotion_update, khong xoay):
  python3 scripts/init_pose.py --ns /robot2 --x -10.6 --y -15.8 --yaw -1.5708

  # 2. Dat bang tay co the lech nhieu vi tri (toi ~0.7m) & sai huong (toi ~180 do):
  python3 scripts/init_pose.py --ns /robot2 --x -10.6 --y -15.8 --yaw -1.5708 --auto-spin
"""
import argparse
import math
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PoseWithCovarianceStamped, TwistStamped
from std_srvs.srv import Empty


class InitialPoseAutoLocalizer(Node):
    def __init__(self, ns: str):
        super().__init__('init_pose_setter')
        self.ns = ns.rstrip('/')
        self.pub_pose = self.create_publisher(PoseWithCovarianceStamped, f'{self.ns}/initialpose', 10)
        self.pub_cmd = self.create_publisher(TwistStamped, f'{self.ns}/cmd_vel', 10)
        self.nomotion_cli = self.create_client(Empty, f'{self.ns}/request_nomotion_update')

        amcl_qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.latest_amcl = None
        self.amcl_count = 0
        self.create_subscription(PoseWithCovarianceStamped, f'{self.ns}/amcl_pose', self._on_amcl, amcl_qos)

    def _on_amcl(self, msg: PoseWithCovarianceStamped):
        self.latest_amcl = msg
        self.amcl_count += 1

    def publish_pose(self, x: float, y: float, yaw: float, cov_xy: float, cov_yaw: float):
        msg = PoseWithCovarianceStamped()
        msg.header.frame_id = 'map'
        msg.pose.pose.position.x = x
        msg.pose.pose.position.y = y
        msg.pose.pose.orientation.z = math.sin(yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(yaw / 2.0)

        cov = [0.0] * 36
        cov[0] = cov_xy
        cov[7] = cov_xy
        cov[35] = cov_yaw
        msg.pose.covariance = cov

        t0 = time.time()
        while self.pub_pose.get_subscription_count() == 0 and (time.time() - t0) < 3.0:
            rclpy.spin_once(self, timeout_sec=0.1)

        for _ in range(3):
            msg.header.stamp = self.get_clock().now().to_msg()
            self.pub_pose.publish(msg)
            rclpy.spin_once(self, timeout_sec=0.1)
            time.sleep(0.15)
        self.get_logger().info(
            f'Published {self.ns}/initialpose: x={x:.2f}, y={y:.2f}, yaw={yaw:.2f} rad '
            f'(cov_xy={cov_xy:.2f}, cov_yaw={cov_yaw:.2f})'
        )

    def _send_twist(self, wz: float):
        tw = TwistStamped()
        tw.header.stamp = self.get_clock().now().to_msg()
        tw.header.frame_id = 'base_link'
        tw.twist.angular.z = float(wz)
        self.pub_cmd.publish(tw)

    def _stop_robot(self):
        for _ in range(5):
            self._send_twist(0.0)
            rclpy.spin_once(self, timeout_sec=0.05)
            time.sleep(0.05)

    def _pose_summary(self):
        if self.latest_amcl is None:
            return None
        p = self.latest_amcl.pose.pose.position
        q = self.latest_amcl.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        cov = self.latest_amcl.pose.covariance
        std_x = math.sqrt(max(0.0, cov[0]))
        std_y = math.sqrt(max(0.0, cov[7]))
        std_yaw = math.sqrt(max(0.0, cov[35]))
        return p.x, p.y, yaw, std_x, std_y, std_yaw

    def auto_spin_converge(self, angular_speed: float = 0.40, max_sec: float = 12.0,
                           target_std_xy: float = 0.12, target_std_yaw: float = 0.12):
        self.get_logger().info(
            f'Bat dau xoay cham tai cho ({angular_speed:.2f} rad/s, toi da {max_sec:.0f}s) de AMCL tu khoa khop...'
        )
        start_count = self.amcl_count
        t0 = time.time()
        last_log = 0.0
        converged = False
        try:
            while (time.time() - t0) < max_sec:
                self._send_twist(angular_speed)
                rclpy.spin_once(self, timeout_sec=0.1)
                elapsed = time.time() - t0
                summary = self._pose_summary()
                if summary and (self.amcl_count > start_count + 2):
                    x, y, yaw, sx, sy, syaw = summary
                    if elapsed - last_log >= 1.5:
                        self.get_logger().info(
                            f'  t={elapsed:4.1f}s | pose=({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.0f} deg) '
                            f'| std=({sx:.3f}m, {sy:.3f}m, {math.degrees(syaw):.1f} deg)'
                        )
                        last_log = elapsed
                    if elapsed >= 3.0 and sx <= target_std_xy and sy <= target_std_xy and syaw <= target_std_yaw:
                        converged = True
                        break
                time.sleep(0.05)
        finally:
            self._stop_robot()

        summary = self._pose_summary()
        if summary:
            x, y, yaw, sx, sy, syaw = summary
            tag = 'CONVERGED' if converged else 'STOPPED (timeout)'
            self.get_logger().info(
                f'[{tag}] {self.ns} -> pose=({x:.2f}, {y:.2f}, yaw={math.degrees(yaw):.1f} deg) '
                f'| std_xy=({sx:.3f}m, {sy:.3f}m), std_yaw={math.degrees(syaw):.1f} deg'
            )
        else:
            self.get_logger().warn(f'Khong nhan duoc {self.ns}/amcl_pose trong luc xoay!')

    def refine_with_nomotion(self, n_calls: int = 5):
        if not self.nomotion_cli.wait_for_service(timeout_sec=3.0):
            return
        for _ in range(n_calls):
            fut = self.nomotion_cli.call_async(Empty.Request())
            rclpy.spin_until_future_complete(self, fut, timeout_sec=2.0)
            time.sleep(0.2)
        self.get_logger().info(f'Called {self.ns}/request_nomotion_update x{n_calls}.')


def main():
    p = argparse.ArgumentParser()
    p.add_argument('--ns', required=True, help='Namespace robot, vd: /robot2')
    p.add_argument('--x', type=float, required=True)
    p.add_argument('--y', type=float, required=True)
    p.add_argument('--yaw', type=float, default=-1.5708, help='Goc uoc luong ban dau (rad)')
    p.add_argument('--auto-spin', action='store_true',
                   help='Tu dong xoay tai cho + mo rong covariance de khac phuc dat lech vi tri & huong')
    p.add_argument('--spin-only', action='store_true',
                   help='Chi xoay tiep de AMCL hoi tu them (KHONG gui lai initialpose)')
    p.add_argument('--cov-xy', type=float, default=None, help='Phuong sai vi tri (m^2)')
    p.add_argument('--cov-yaw', type=float, default=None, help='Phuong sai goc (rad^2)')
    p.add_argument('--spin-sec', type=float, default=12.0, help='Thoi gian xoay toi da (s)')
    args = p.parse_args()

    # Neu bat --auto-spin, tu dong mo rong covariance de phu lech vi tri (~0.7m) va lech huong (len toi 180 deg)
    cov_xy = args.cov_xy if args.cov_xy is not None else (0.50 if args.auto_spin else 0.15)
    cov_yaw = args.cov_yaw if args.cov_yaw is not None else (2.50 if args.auto_spin else 0.05)

    rclpy.init()
    node = InitialPoseAutoLocalizer(args.ns)
    try:
        if not args.spin_only:
            node.publish_pose(args.x, args.y, args.yaw, cov_xy, cov_yaw)
        if args.auto_spin or args.spin_only:
            node.auto_spin_converge(max_sec=args.spin_sec)
        else:
            node.refine_with_nomotion(5)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
