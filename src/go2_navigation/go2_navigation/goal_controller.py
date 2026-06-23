#!/usr/bin/env python3
"""
goal_controller.py

Unitree Go2 robotunu /odom verisine gore belirlenen hedef (x, y) noktasina
yonlendiren basit bir "go-to-goal" P-controller node'u.

Mantik:
  1. /odom topic'inden robotun guncel pozisyonunu ve yonelimini (yaw) okur.
  2. Hedef noktaya olan mesafe ve acisal hatayi hesaplar.
  3. Once robotu hedefe dogru cevirir (acisal hata buyukse sadece doner),
     sonra hem ileri hem donerek hedefe yaklasir.
  4. Hedefe yeterince yaklasinca robotu durdurur.

Calistirma:
  ros2 run go2_navigation goal_controller --ros-args -p goal_x:=2.0 -p goal_y:=1.0
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def quaternion_to_yaw(q):
    """Quaternion'dan yaw (z ekseni etrafindaki donme) acisini hesaplar."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class GoalController(Node):
    def __init__(self):
        super().__init__('goal_controller')

        # --- Parametreler (launch dosyasi veya CLI'dan degistirilebilir) ---
        self.declare_parameter('goal_x', 2.0)
        self.declare_parameter('goal_y', 0.0)
        self.declare_parameter('distance_tolerance', 0.15)   # metre
        self.declare_parameter('angle_tolerance', 0.10)       # radyan (~5.7 derece)
        self.declare_parameter('max_linear_speed', 0.35)      # m/s
        self.declare_parameter('max_angular_speed', 0.6)      # rad/s
        self.declare_parameter('k_linear', 0.6)                # P-kazanci (dogrusal)
        self.declare_parameter('k_angular', 1.2)               # P-kazanci (acisal)

        self.goal_x = self.get_parameter('goal_x').value
        self.goal_y = self.get_parameter('goal_y').value
        self.dist_tol = self.get_parameter('distance_tolerance').value
        self.angle_tol = self.get_parameter('angle_tolerance').value
        self.max_lin = self.get_parameter('max_linear_speed').value
        self.max_ang = self.get_parameter('max_angular_speed').value
        self.k_lin = self.get_parameter('k_linear').value
        self.k_ang = self.get_parameter('k_angular').value

        self.goal_reached = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )

        # Kontrol dongusunu sabit periyotla calistirmak icin timer (10 Hz)
        self.timer = self.create_timer(0.1, self.control_loop)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        self.get_logger().info(
            f'Goal controller baslatildi. Hedef: ({self.goal_x:.2f}, {self.goal_y:.2f})'
        )

    def odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom_received = True

    def set_goal(self, x: float, y: float):
        """Disaridan (orn. waypoint_navigator) yeni hedef atamak icin kullanilir."""
        self.goal_x = x
        self.goal_y = y
        self.goal_reached = False
        self.get_logger().info(f'Yeni hedef atandi: ({x:.2f}, {y:.2f})')

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if not self.odom_received:
            return  # henuz odom verisi gelmedi

        dx = self.goal_x - self.current_x
        dy = self.goal_y - self.current_y
        distance = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)

        # Acisal hatayi [-pi, pi] araligina normalize et
        angle_error = target_angle - self.current_yaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        cmd = Twist()

        if distance <= self.dist_tol:
            # Hedefe ulasildi
            self.stop_robot()
            if not self.goal_reached:
                self.get_logger().info('Hedefe ulasildi!')
                self.goal_reached = True
            return

        self.goal_reached = False

        if abs(angle_error) > self.angle_tol:
            # Once dogru yone don (yerinde donus)
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * angle_error))
        else:
            # Yon dogru, hem ileri git hem kucuk duzeltme yap
            cmd.linear.x = max(0.0, min(self.max_lin, self.k_lin * distance))
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * angle_error))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = GoalController()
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
