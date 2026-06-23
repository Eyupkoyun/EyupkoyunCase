#!/usr/bin/env python3
"""
demo_sequence.py

Demo node'u: iki asamali gosterim.

  ASAMA 1 — SQUARE : Kucuk 1x1 m kare cizer (waypoint gosterimi).
  ASAMA 2 — AVOID  : LiDAR ile engel algilama + kacinama yaparak hedefe gider.

Calistirma:
  ros2 run go2_navigation demo_sequence \
      --ros-args -p goal_x:=3.8 -p goal_y:=0.0
"""

import math
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class DemoSequence(Node):

    # Kare waypoint'leri — negatif X bolgesi (engel nerede olursa olsun guvende)
    # (0,0) → asagi → sola-asagi → sola-yukari → basa
    SQUARE = [(0.0, -1.0), (-1.0, -1.0), (-1.0, 0.0), (0.0, 0.0)]

    def __init__(self):
        super().__init__('demo_sequence')

        self.declare_parameter('goal_x', 4.5)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('front_cone_deg',       50.0)
        self.declare_parameter('obstacle_threshold_m',  0.6)
        self.declare_parameter('avoidance_turn_deg',   50.0)
        self.declare_parameter('avoidance_fwd_dist_m',  1.1)
        self.declare_parameter('distance_tolerance',    0.25)
        self.declare_parameter('angle_tolerance',       0.10)
        self.declare_parameter('max_linear_speed',      0.35)
        self.declare_parameter('max_angular_speed',     0.6)
        self.declare_parameter('k_linear',              0.6)
        self.declare_parameter('k_angular',             1.2)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value

        cone_deg = self.get_parameter('front_cone_deg').value
        self.front_cone_half = math.radians(cone_deg / 2.0)
        self.obs_thresh      = self.get_parameter('obstacle_threshold_m').value
        self.avoid_turn_rad  = math.radians(
            self.get_parameter('avoidance_turn_deg').value)
        self.avoid_fwd_dist  = self.get_parameter('avoidance_fwd_dist_m').value

        self.dist_tol  = self.get_parameter('distance_tolerance').value
        self.angle_tol = self.get_parameter('angle_tolerance').value
        self.max_lin   = self.get_parameter('max_linear_speed').value
        self.max_ang   = self.get_parameter('max_angular_speed').value
        self.k_lin     = self.get_parameter('k_linear').value
        self.k_ang     = self.get_parameter('k_angular').value

        # ── Durum makinesi ─────────────────────────────────────────────
        # SQUARE_NAV → SQUARE_DONE → AVOID_SEEK → AVOID_TURN → AVOID_FWD → DONE
        self.phase        = 'SQUARE_NAV'
        self.sq_idx       = 0           # mevcut kare waypoint indeksi

        # AVOID state icin
        self.avoid_yaw_target   = 0.0
        self.avoid_fwd_start_x  = 0.0
        self.avoid_fwd_start_y  = 0.0
        self.obstacle_in_front  = False
        self.clear_count        = 0
        CLEAR_NEEDED            = 8
        self.CLEAR_NEEDED       = CLEAR_NEEDED

        # Sensor
        self.x    = 0.0
        self.y    = 0.0
        self.yaw  = 0.0
        self.odom_ok = False
        self.scan_ok = False

        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom/ground_truth', self._odom_cb, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self._scan_cb, 10)
        self.timer = self.create_timer(0.1, self._loop)

        self.get_logger().info(
            f'Demo basliyor!\n'
            f'  ASAMA 1: 1x1 m kare\n'
            f'  ASAMA 2: Önce waypoint görevi sonra engelden kaçarak hedefe ulaşma görevi, HEDEF:-> ({self.goal_x}, {self.goal_y})'
        )

    # ── Callback'ler ───────────────────────────────────────────────────

    def _odom_cb(self, msg):
        self.x   = msg.pose.pose.position.x
        self.y   = msg.pose.pose.position.y
        self.yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom_ok = True

    def _scan_cb(self, msg):
        min_r = float('inf')
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            a = msg.angle_min + i * msg.angle_increment
            if abs(a) <= self.front_cone_half and r < min_r:
                min_r = r
        self.obstacle_in_front = (min_r < self.obs_thresh)
        self.scan_ok = True
        if self.obstacle_in_front:
            self.clear_count = 0

    # ── Yardimci ───────────────────────────────────────────────────────

    def _stop(self):
        self.cmd_pub.publish(Twist())

    def _norm(self, a):
        return math.atan2(math.sin(a), math.cos(a))

    def _go_to(self, tx, ty) -> bool:
        dx = tx - self.x
        dy = ty - self.y
        dist = math.hypot(dx, dy)
        if dist <= self.dist_tol:
            self._stop()
            return True
        ae = self._norm(math.atan2(dy, dx) - self.yaw)
        cmd = Twist()
        if abs(ae) > self.angle_tol:
            cmd.linear.x  = 0.0
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * ae))
        else:
            cmd.linear.x  = max(0.0, min(self.max_lin, self.k_lin * dist))
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * ae))
        self.cmd_pub.publish(cmd)
        return False

    def _rotate_to(self, target_yaw) -> bool:
        err = self._norm(target_yaw - self.yaw)
        if abs(err) <= self.angle_tol:
            self._stop()
            return True
        cmd = Twist()
        cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * err))
        self.cmd_pub.publish(cmd)
        return False

    # ── Ana dongu ──────────────────────────────────────────────────────

    def _loop(self):
        if not self.odom_ok:
            return

        # ── ASAMA 1: KARE ─────────────────────────────────────────────
        if self.phase == 'SQUARE_NAV':
            if self.sq_idx >= len(self.SQUARE):
                self.phase = 'AVOID_SEEK'
                self.get_logger().info(
                    'ASAMA 1 TAMAMLANDI. ASAMA 2: Engelden kaçınarak hedefe ulaşma.')
                return

            wx, wy = self.SQUARE[self.sq_idx]
            done = self._go_to(wx, wy)
            if done:
                self.get_logger().info(
                    f'Kare waypoint {self.sq_idx+1}/{len(self.SQUARE)}: '
                    f'({wx:.1f}, {wy:.1f}) ulasildi.')
                self.sq_idx += 1

        # ── ASAMA 2: ENGEL KACINMALI NAVIGASYON ───────────────────────
        elif self.phase == 'AVOID_SEEK':
            if not self.scan_ok:
                self.get_logger().info('LiDAR bekleniyor...', once=True)
                return
            if self.obstacle_in_front:
                self.avoid_yaw_target = self._norm(
                    self.yaw - self.avoid_turn_rad)
                self.phase = 'AVOID_TURN'
                self.get_logger().warn(
                    f'Engel algilandi - manevra yap')
                self._stop()
                return
            done = self._go_to(self.goal_x, self.goal_y)
            if done:
                self.get_logger().info('Hedef noktaya ulaşıldı - Demo tamamlandi.')
                self.phase = 'DONE'

        elif self.phase == 'AVOID_TURN':
            if self._rotate_to(self.avoid_yaw_target):
                self.avoid_fwd_start_x = self.x
                self.avoid_fwd_start_y = self.y
                self.phase = 'AVOID_FWD'
                self.get_logger().info('Manevra tamam, ilerleniyor...')

        elif self.phase == 'AVOID_FWD':
            if self.obstacle_in_front:
                self.avoid_yaw_target = self._norm(
                    self.yaw - self.avoid_turn_rad)
                self.phase = 'AVOID_TURN'
                self._stop()
                return
            dist = math.hypot(self.x - self.avoid_fwd_start_x,
                              self.y - self.avoid_fwd_start_y)
            if dist >= self.avoid_fwd_dist:
                self.clear_count += 1
                if self.clear_count >= self.CLEAR_NEEDED:
                    self.phase = 'AVOID_SEEK'
                    self.clear_count = 0
                    self.get_logger().info('Manevra bitti hedefe ilerle.')
                else:
                    self._stop()
            else:
                cmd = Twist()
                cmd.linear.x = self.max_lin * 0.7
                self.cmd_pub.publish(cmd)

        elif self.phase == 'DONE':
            self._stop()


def main(args=None):
    rclpy.init(args=args)
    node = DemoSequence()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._stop()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
