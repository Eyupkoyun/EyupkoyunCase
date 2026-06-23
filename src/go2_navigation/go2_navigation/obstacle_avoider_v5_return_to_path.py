#!/usr/bin/env python3
"""
obstacle_avoider.py  (v5 - LiDAR tabanlı + engel sonrasi yola don)

Durum makinesi:
  SEEK_GOAL      : /scan izle, on konide engel yoksa hedefe git.
  AVOID_TURN     : Robotu yanlamasina cevir (yaw set-point).
  AVOID_FWD      : Ileri giderek engeli sol/sag geride birak.
  RETURN_TO_PATH : Baslangic-hedef dogrultusuna (kirmizi eksene) geri don.
  SEEK_GOAL      : Dogrultudan hedefe devam et.

Yedek (karsılastirma icin):
  obstacle_avoider_v4_working.py — engel sonrasi direkt hedefe giden versiyon

Calistirma:
  ros2 run go2_navigation obstacle_avoider \
      --ros-args -p goal_x:=2.0 -p goal_y:=0.0

Parametreler:
  goal_x / goal_y              : Hedef koordinatlari
  start_x / start_y            : Baslangic koordinatlari (yol hesabi icin)
  front_cone_deg               : On algilama konisi genisligi (derece)
  obstacle_threshold_m         : Engel algilama esigi (metre)
  avoidance_turn_deg           : Yan donus miktari (derece)
  avoidance_fwd_dist_m         : Donustan sonra ilerleme mesafesi (metre)
  path_return_lookahead_m      : Yola donunce hedefe ne kadar ilerde bakilacak (metre)
  distance_tolerance           : Hedefe varis toleransi (metre)
  angle_tolerance              : Yon duzeltme toleransi (radyan)
  max_linear_speed             : Maksimum ilerleme hizi (m/s)
  max_angular_speed            : Maksimum donus hizi (rad/s)
  k_linear / k_angular         : P-kontrolor kazanimlari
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


class ObstacleAvoider(Node):
    """
    Durum makinesi:
        SEEK_GOAL → AVOID_TURN → AVOID_FWD → RETURN_TO_PATH → SEEK_GOAL
    """

    def __init__(self):
        super().__init__('obstacle_avoider')

        # ── Parametreler ───────────────────────────────────────────────
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('start_x', 0.0)   # Baslangic X (yol dogrusu icin)
        self.declare_parameter('start_y', 0.0)   # Baslangic Y (yol dogrusu icin)

        # Laser algilama
        self.declare_parameter('front_cone_deg', 60.0)
        self.declare_parameter('obstacle_threshold_m', 0.8)

        # Kacis hareketi
        self.declare_parameter('avoidance_turn_deg', 50.0)
        self.declare_parameter('avoidance_fwd_dist_m', 0.8)

        # Yola donus
        self.declare_parameter('path_return_lookahead_m', 0.3)

        # Kontrol
        self.declare_parameter('distance_tolerance', 0.15)
        self.declare_parameter('angle_tolerance', 0.08)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.6)
        self.declare_parameter('k_linear', 0.6)
        self.declare_parameter('k_angular', 1.4)

        self.goal_x  = self.get_parameter('goal_x').value
        self.goal_y  = self.get_parameter('goal_y').value
        self.start_x = self.get_parameter('start_x').value
        self.start_y = self.get_parameter('start_y').value

        self.front_cone_half = math.radians(
            self.get_parameter('front_cone_deg').value / 2.0)
        self.obs_thresh     = self.get_parameter('obstacle_threshold_m').value
        self.avoid_turn_rad = math.radians(
            self.get_parameter('avoidance_turn_deg').value)
        self.avoid_fwd_dist = self.get_parameter('avoidance_fwd_dist_m').value
        self.path_lookahead = self.get_parameter('path_return_lookahead_m').value

        self.dist_tol  = self.get_parameter('distance_tolerance').value
        self.angle_tol = self.get_parameter('angle_tolerance').value
        self.max_lin   = self.get_parameter('max_linear_speed').value
        self.max_ang   = self.get_parameter('max_angular_speed').value
        self.k_lin     = self.get_parameter('k_linear').value
        self.k_ang     = self.get_parameter('k_angular').value

        # ── Durum makinesi ─────────────────────────────────────────────
        self.state        = 'SEEK_GOAL'
        self.goal_reached = False

        # AVOID_TURN
        self.avoid_yaw_target   = 0.0

        # AVOID_FWD
        self.avoid_fwd_start_x  = 0.0
        self.avoid_fwd_start_y  = 0.0

        # RETURN_TO_PATH — gidilecek hedef nokta (yol dogrusu uzerinde)
        self.path_target_x = 0.0
        self.path_target_y = 0.0

        # Engel gecildikten sonra kisa hysteresis
        self.clear_count  = 0
        self.CLEAR_NEEDED = 8

        # ── Odom / Laser verileri ──────────────────────────────────────
        self.current_x    = 0.0
        self.current_y    = 0.0
        self.current_yaw  = 0.0
        self.odom_received = False
        self.obstacle_in_front = False

        # ── Publisher / Subscriber ─────────────────────────────────────
        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            f'[v5] LiDAR Obstacle Avoider baslatildi. '
            f'Hedef=({self.goal_x:.2f},{self.goal_y:.2f}) | '
            f'Baslangic=({self.start_x:.2f},{self.start_y:.2f}) | '
            f'Engel esigi={self.obs_thresh:.2f}m'
        )

    # ── Callback'ler ───────────────────────────────────────────────────

    def odom_callback(self, msg: Odometry):
        self.current_x   = msg.pose.pose.position.x
        self.current_y   = msg.pose.pose.position.y
        self.current_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom_received = True

    def scan_callback(self, msg: LaserScan):
        """On konideki minimum mesafeyi kontrol eder."""
        n = len(msg.ranges)
        if n == 0:
            return
        angle_min = msg.angle_min
        angle_inc = msg.angle_increment
        min_range = float('inf')
        for i, r in enumerate(msg.ranges):
            if not math.isfinite(r) or r < msg.range_min or r > msg.range_max:
                continue
            angle = angle_min + i * angle_inc
            if abs(angle) <= self.front_cone_half:
                if r < min_range:
                    min_range = r
        self.obstacle_in_front = (min_range < self.obs_thresh)
        if self.obstacle_in_front:
            self.clear_count = 0

    # ── Yardimci fonksiyonlar ──────────────────────────────────────────

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def normalize_angle(self, a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def go_to_point(self, tx: float, ty: float) -> bool:
        """Verilen noktaya P-controller ile gider. Ulasinca True dondurur."""
        dx = tx - self.current_x
        dy = ty - self.current_y
        dist = math.hypot(dx, dy)
        if dist <= self.dist_tol:
            self.stop_robot()
            return True
        target_angle = math.atan2(dy, dx)
        angle_error  = self.normalize_angle(target_angle - self.current_yaw)
        cmd = Twist()
        if abs(angle_error) > self.angle_tol:
            cmd.linear.x  = 0.0
            cmd.angular.z = max(-self.max_ang,
                                min(self.max_ang, self.k_ang * angle_error))
        else:
            cmd.linear.x  = max(0.0, min(self.max_lin, self.k_lin * dist))
            cmd.angular.z = max(-self.max_ang,
                                min(self.max_ang, self.k_ang * angle_error))
        self.cmd_pub.publish(cmd)
        return False

    def rotate_to_yaw(self, target_yaw: float) -> bool:
        """Belirtilen yaw'a doner. Ulasinca True dondurur."""
        error = self.normalize_angle(target_yaw - self.current_yaw)
        if abs(error) <= self.angle_tol:
            self.stop_robot()
            return True
        cmd = Twist()
        cmd.linear.x  = 0.0
        cmd.angular.z = max(-self.max_ang,
                            min(self.max_ang, self.k_ang * error))
        self.cmd_pub.publish(cmd)
        return False

    def compute_path_target(self) -> tuple[float, float]:
        """
        Baslangic→hedef dogrusu uzerinde robotun izdusumunu hesaplar,
        oradan bir 'lookahead' kadar ilerideki noktayi dondurur.

        Matematik:
          d  = normalize(goal - start)
          t  = dot(current - start, d)   # dogrultu boyunca ilerleme
          p  = start + t*d               # dogrusu uzerindeki en yakin nokta
          p' = p + lookahead * d         # biraz ilerisine bak
        """
        sx, sy = self.start_x, self.start_y
        gx, gy = self.goal_x, self.goal_y
        dx = gx - sx
        dy = gy - sy
        norm = math.hypot(dx, dy)
        if norm < 1e-6:
            return gx, gy          # Baslangic = hedef; direkt oraya git
        d_x, d_y = dx / norm, dy / norm

        # Robotun dogrusu uzerindeki izdusumu
        rel_x = self.current_x - sx
        rel_y = self.current_y - sy
        t = rel_x * d_x + rel_y * d_y

        # Lookahead ekle, ama hedefi gecme
        t_target = min(t + self.path_lookahead, norm)

        px = sx + t_target * d_x
        py = sy + t_target * d_y
        return px, py

    # ── Ana kontrol dongusu ────────────────────────────────────────────

    def control_loop(self):
        if not self.odom_received or self.goal_reached:
            return

        # ── SEEK_GOAL ──────────────────────────────────────────────────
        if self.state == 'SEEK_GOAL':
            if self.obstacle_in_front:
                self.avoid_yaw_target = self.normalize_angle(
                    self.current_yaw - self.avoid_turn_rad)   # saga don
                self.state = 'AVOID_TURN'
                self.get_logger().warn(
                    f'[SCAN] On konide engel! '
                    f'AVOID_TURN -> hedef_yaw='
                    f'{math.degrees(self.avoid_yaw_target):.1f}deg'
                )
                self.stop_robot()
                return

            reached = self.go_to_point(self.goal_x, self.goal_y)
            if reached:
                self.get_logger().info('Hedefe ulasildi! Robot duruyor.')
                self.goal_reached = True

        # ── AVOID_TURN ─────────────────────────────────────────────────
        elif self.state == 'AVOID_TURN':
            done = self.rotate_to_yaw(self.avoid_yaw_target)
            if done:
                self.avoid_fwd_start_x = self.current_x
                self.avoid_fwd_start_y = self.current_y
                self.state = 'AVOID_FWD'
                self.get_logger().info(
                    f'Donus tamam. AVOID_FWD -> '
                    f'{self.avoid_fwd_dist:.2f}m ileri gidilecek.'
                )

        # ── AVOID_FWD ──────────────────────────────────────────────────
        elif self.state == 'AVOID_FWD':
            if self.obstacle_in_front:
                # Hala engel var, tekrar don
                self.avoid_yaw_target = self.normalize_angle(
                    self.current_yaw - self.avoid_turn_rad)
                self.state = 'AVOID_TURN'
                self.get_logger().warn(
                    'AVOID_FWD sirasinda engel hala var! Tekrar AVOID_TURN.'
                )
                self.stop_robot()
                return

            dist_moved = math.hypot(
                self.current_x - self.avoid_fwd_start_x,
                self.current_y - self.avoid_fwd_start_y,
            )
            if dist_moved >= self.avoid_fwd_dist:
                self.clear_count += 1
                if self.clear_count >= self.CLEAR_NEEDED:
                    # Engel geride kaldi: yola geri don
                    self.path_target_x, self.path_target_y = \
                        self.compute_path_target()
                    self.state = 'RETURN_TO_PATH'
                    self.clear_count = 0
                    self.get_logger().info(
                        f'Engel gecildi. RETURN_TO_PATH -> '
                        f'hedef=({self.path_target_x:.2f},'
                        f'{self.path_target_y:.2f})'
                    )
                else:
                    self.stop_robot()   # hysteresis bekle
            else:
                # Duz ileri git
                cmd = Twist()
                cmd.linear.x = self.max_lin * 0.7
                self.cmd_pub.publish(cmd)

        # ── RETURN_TO_PATH ─────────────────────────────────────────────
        elif self.state == 'RETURN_TO_PATH':
            # Yola geri donme sirasinda engel cikabilir
            if self.obstacle_in_front:
                self.avoid_yaw_target = self.normalize_angle(
                    self.current_yaw - self.avoid_turn_rad)
                self.state = 'AVOID_TURN'
                self.get_logger().warn(
                    'RETURN_TO_PATH sirasinda engel! Tekrar AVOID_TURN.'
                )
                self.stop_robot()
                return

            reached = self.go_to_point(self.path_target_x, self.path_target_y)
            if reached:
                self.state = 'SEEK_GOAL'
                self.get_logger().info(
                    'Yola geri donuldu. SEEK_GOAL -> hedefe devam.'
                )


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop_robot()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
