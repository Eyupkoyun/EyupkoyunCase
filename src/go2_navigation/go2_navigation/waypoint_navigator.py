#!/usr/bin/env python3
"""
waypoint_navigator.py

Birden fazla hedef noktasini (waypoint) sirayla ziyaret eden node.
GoalController ile ayni go-to-goal mantigini kullanir, fark olarak
bir waypoint listesi tutar ve her hedefe ulasildiginda otomatik olarak
listedeki bir sonraki noktaya gecer.

Calistirma (varsayilan waypoint listesi ile):
  ros2 run go2_navigation waypoint_navigator

Ozel waypoint listesi vermek icin (x1,y1;x2,y2;...) formatinda string parametre:
  ros2 run go2_navigation waypoint_navigator --ros-args -p waypoints:="'1.0,0.0;1.0,1.0;0.0,1.0'"
"""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry


def quaternion_to_yaw(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def parse_waypoints(waypoints_str: str):
    """'x1,y1;x2,y2;...' formatindaki string'i [(x1,y1), (x2,y2), ...] listesine cevirir."""
    points = []
    for pair in waypoints_str.split(';'):
        pair = pair.strip()
        if not pair:
            continue
        x_str, y_str = pair.split(',')
        points.append((float(x_str), float(y_str)))
    return points


class WaypointNavigator(Node):
    def __init__(self):
        super().__init__('waypoint_navigator')

        # Kucuk guvenli kare — az yol = az drift birikim
        # (0,0) → asagi → dogu → yukari → basa
        # Max X=1.5: engel (3.0)'dan 1.3m uzakta
        default_waypoints = '0.0,-1.5;1.5,-1.5;1.5,0.0;0.0,0.0'

        self.declare_parameter('waypoints', default_waypoints)
        self.declare_parameter('distance_tolerance', 0.25)  # drift toleransi icin arttirildi
        self.declare_parameter('angle_tolerance', 0.10)
        self.declare_parameter('max_linear_speed', 0.35)
        self.declare_parameter('max_angular_speed', 0.6)
        self.declare_parameter('k_linear', 0.6)
        self.declare_parameter('k_angular', 1.2)
        self.declare_parameter('loop', False)  # True ise listeyi basa sararak sonsuz tekrar eder

        waypoints_str = self.get_parameter('waypoints').value
        self.waypoints = parse_waypoints(waypoints_str)
        self.current_idx = 0
        self.loop = self.get_parameter('loop').value

        self.dist_tol = self.get_parameter('distance_tolerance').value
        self.angle_tol = self.get_parameter('angle_tolerance').value
        self.max_lin = self.get_parameter('max_linear_speed').value
        self.max_ang = self.get_parameter('max_angular_speed').value
        self.k_lin = self.get_parameter('k_linear').value
        self.k_ang = self.get_parameter('k_angular').value

        self.all_done = False

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_callback, 10
        )
        self.timer = self.create_timer(0.1, self.control_loop)

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_yaw = 0.0
        self.odom_received = False

        self.get_logger().info(
            f'Waypoint navigator baslatildi. {len(self.waypoints)} waypoint: {self.waypoints}'
        )

    def odom_callback(self, msg: Odometry):
        self.current_x = msg.pose.pose.position.x
        self.current_y = msg.pose.pose.position.y
        self.current_yaw = quaternion_to_yaw(msg.pose.pose.orientation)
        self.odom_received = True

    def stop_robot(self):
        self.cmd_pub.publish(Twist())

    def control_loop(self):
        if not self.odom_received or self.all_done:
            if self.all_done:
                self.stop_robot()
            return

        if self.current_idx >= len(self.waypoints):
            if self.loop:
                self.current_idx = 0
                self.get_logger().info('Tum waypointler tamamlandi, listeye geri donuluyor.')
            else:
                self.get_logger().info('Tum waypointler tamamlandi. Robot durduruluyor.')
                self.all_done = True
                self.stop_robot()
                return

        goal_x, goal_y = self.waypoints[self.current_idx]

        dx = goal_x - self.current_x
        dy = goal_y - self.current_y
        distance = math.hypot(dx, dy)
        target_angle = math.atan2(dy, dx)

        angle_error = target_angle - self.current_yaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        cmd = Twist()

        if distance <= self.dist_tol:
            self.get_logger().info(
                f'Waypoint {self.current_idx + 1}/{len(self.waypoints)} ulasildi: '
                f'({goal_x:.2f}, {goal_y:.2f})'
            )
            self.current_idx += 1
            self.stop_robot()
            return

        if abs(angle_error) > self.angle_tol:
            cmd.linear.x = 0.0
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * angle_error))
        else:
            cmd.linear.x = max(0.0, min(self.max_lin, self.k_lin * distance))
            cmd.angular.z = max(-self.max_ang, min(self.max_ang, self.k_ang * angle_error))

        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = WaypointNavigator()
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
