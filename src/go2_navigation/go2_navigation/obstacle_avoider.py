#!/usr/bin/env python3
"""
obstacle_avoider.py  (v4 - LiDAR tabanlı, LaserScan kullanir)

Mantik:
  SEEK_GOAL : /scan mesafeleri izlenir; on konide engel varsa AVOID_TURN'a gec.
  AVOID_TURN: Robotu sabit bir aci kadar (yaw set-point) dondurur.
  AVOID_FWD : Ileri giderek engeli sollama noktasina ulas.
  SEEK_GOAL : Engel gerilerde kalinca hedefe yeniden yon al.

Calistirma:
  ros2 run go2_navigation obstacle_avoider \
      --ros-args -p goal_x:=2.0 -p goal_y:=0.0

Parametreler (CLI ile degistirilebilir):
  goal_x / goal_y              : Hedef koordinatlari
  front_cone_deg               : On algilama konisi (derece, toplam genislik)
  obstacle_threshold_m         : Engel algilama mesafesi (metre)
  avoidance_turn_deg           : Yan donusun miktari (derece)
  avoidance_fwd_dist_m         : Donustan sonra ilerleme mesafesi (metre)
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

    # -------------------------------------------------------------------
    # Durum makinesi:  SEEK_GOAL  →  AVOID_TURN  →  AVOID_FWD  →  SEEK_GOAL
    # -------------------------------------------------------------------

    def __init__(self):
        super().__init__('obstacle_avoider')

        # ── Parametreler ───────────────────────────────────────────────
        self.declare_parameter('goal_x', 5.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('obstacle_x', 3.0)
        self.declare_parameter('obstacle_y', 0.0)

        # Laser algilama
        self.declare_parameter('front_cone_deg', 60.0)      # On koni genisligi (derece)
        self.declare_parameter('obstacle_threshold_m', 0.8) # Engel esigi (metre)

        # Kacis hareketi
        self.declare_parameter('avoidance_turn_deg', 50.0)  # Yan donus miktari (derece)
        self.declare_parameter('avoidance_fwd_dist_m', 0.8) # Ilerleme mesafesi (metre)

        # Kontrol parametreleri
        self.declare_parameter('distance_tolerance', 0.15)
        self.declare_parameter('angle_tolerance', 0.08)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.6)
        self.declare_parameter('k_linear', 0.6)
        self.declare_parameter('k_angular', 1.4)

        self.goal_x     = self.get_parameter('goal_x').value
        self.goal_y     = self.get_parameter('goal_y').value
        self.obs_x      = self.get_parameter('obstacle_x').value
        self.obs_y      = self.get_parameter('obstacle_y').value

        half_cone = math.radians(self.get_parameter('front_cone_deg').value / 2.0)
        self.front_cone_half = half_cone
        self.obs_thresh = self.get_parameter('obstacle_threshold_m').value

        self.avoid_turn_rad = math.radians(self.get_parameter('avoidance_turn_deg').value)
        self.avoid_fwd_dist = self.get_parameter('avoidance_fwd_dist_m').value

        self.dist_tol   = self.get_parameter('distance_tolerance').value
        self.angle_tol  = self.get_parameter('angle_tolerance').value
        self.max_lin    = self.get_parameter('max_linear_speed').value
        self.max_ang    = self.get_parameter('max_angular_speed').value
        self.k_lin      = self.get_parameter('k_linear').value
        self.k_ang      = self.get_parameter('k_angular').value

        # ── Durum degiskenleri ─────────────────────────────────────────
        self.state        = 'SEEK_GOAL'
        self.goal_reached = False

        # AVOID_TURN: hedef yaw acisi
        self.avoid_yaw_target = 0.0

        # AVOID_FWD: baslangic konumu
        self.avoid_fwd_start_x = 0.0
        self.avoid_fwd_start_y = 0.0

        # Engel yokken bekleme sayaci (kisa gecis geucikmesi)
        self.clear_count   = 0
        self.CLEAR_NEEDED  = 8   # Bu kadar ardisik temiz scan sonrasi normal moda don

        # ── Odom/Laser bilgisi ─────────────────────────────────────────
        self.current_x   = 0.0
        self.current_y   = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        self.obstacle_in_front = False  # Son scan'den gelen engel bilgisi

        # ── Publisher / Subscriber ─────────────────────────────────────
        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10)
        self.scan_sub = self.create_subscription(
            LaserScan, '/scan', self.scan_callback, 10)

        self.timer = self.create_timer(0.1, self.control_loop)

        self.get_logger().info(
            f'LiDAR Obstacle Avoider baslatildi. '
            f'Hedef=({self.goal_x:.2f},{self.goal_y:.2f}) | '
            f'Engel esigi={self.obs_thresh:.2f}m | '
            f'On koni=+-{math.degrees(self.front_cone_half):.0f}deg'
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
            # Robota gore on kon: +-front_cone_half
            if abs(angle) <= self.front_cone_half:
                if r < min_range:
                    min_range = r

        self.obstacle_in_front = (min_range < self.obs_thresh)

        if self.obstacle_in_front:
            self.clear_count = 0   # sayaci sifirla

    # ── Yardimci fonksiyonlar ──────────────────────────────────────────

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def normalize_angle(self, a: float) -> float:
        return math.atan2(math.sin(a), math.cos(a))

    def go_to_point(self, tx: float, ty: float) -> bool:
        """Hedefe gider; ulasinca True dondurur."""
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
            cmd.angular.z = max(-self.max_ang, min(self.max_ang,
                                                   self.k_ang * angle_error))
        else:
            cmd.linear.x  = max(0.0, min(self.max_lin, self.k_lin * dist))
            cmd.angular.z = max(-self.max_ang, min(self.max_ang,
                                                   self.k_ang * angle_error))
        self.cmd_pub.publish(cmd)
        return False

    def rotate_to_yaw(self, target_yaw: float) -> bool:
        """Belirtilen yaw'a doner; ulasinca True dondurur."""
        error = self.normalize_angle(target_yaw - self.current_yaw)
        if abs(error) <= self.angle_tol:
            self.stop_robot()
            return True
        cmd = Twist()
        cmd.linear.x  = 0.0
        cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * error))
        self.cmd_pub.publish(cmd)
        return False

    # ── Ana kontrol dongusu ────────────────────────────────────────────

    def control_loop(self):
        if not self.odom_received or self.goal_reached:
            return

        # ────────────────────────────────────────────
        if self.state == 'SEEK_GOAL':
            if self.obstacle_in_front:
                # Engel algilandi: saga don
                self.avoid_yaw_target = self.normalize_angle(
                    self.current_yaw - self.avoid_turn_rad   # sola kacinma icin + yap
                )
                self.state = 'AVOID_TURN'
                self.get_logger().warn(
                    f'[SCAN] On konide engel! AVOID_TURN -> yaw hedef='
                    f'{math.degrees(self.avoid_yaw_target):.1f}deg'
                )
                self.stop_robot()
                return

            reached = self.go_to_point(self.goal_x, self.goal_y)
            if reached:
                self.get_logger().info('Hedefe ulasildi! Robot duruyor.')
                self.goal_reached = True

        # ────────────────────────────────────────────
        elif self.state == 'AVOID_TURN':
            done = self.rotate_to_yaw(self.avoid_yaw_target)
            if done:
                # Ilerleme baslangic noktasini kaydet
                self.avoid_fwd_start_x = self.current_x
                self.avoid_fwd_start_y = self.current_y
                self.state = 'AVOID_FWD'
                self.get_logger().info(
                    f'Donus tamamlandi. AVOID_FWD -> '
                    f'{self.avoid_fwd_dist:.2f}m ileri gidilecek.'
                )

        # ────────────────────────────────────────────
        elif self.state == 'AVOID_FWD':
            # Engel hala ondeyse tekrar don
            if self.obstacle_in_front:
                self.avoid_yaw_target = self.normalize_angle(
                    self.current_yaw - self.avoid_turn_rad
                )
                self.state = 'AVOID_TURN'
                self.get_logger().warn(
                    'AVOID_FWD sirasinda hala engel var! Tekrar AVOID_TURN.'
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
                    self.state = 'SEEK_GOAL'
                    self.clear_count = 0
                    self.get_logger().info(
                        'Engel gecildi. SEEK_GOAL moduna donuluyor.'
                    )
                else:
                    # Biraz daha bekle / ilerlemeye devam et
                    self.stop_robot()
            else:
                # Duz ileri git
                cmd = Twist()
                cmd.linear.x = self.max_lin * 0.7
                self.cmd_pub.publish(cmd)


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
