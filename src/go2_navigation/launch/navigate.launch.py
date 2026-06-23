#!/usr/bin/env python3
"""
navigate.launch.py

Go2 simülasyonunu + navigasyon node'larını tek komutla başlatır.

Kullanım:
  # Sadece hedef kontrolcü:
  ros2 launch go2_navigation navigate.launch.py mode:=goal goal_x:=2.0 goal_y:=0.0

  # Engel kaçınmalı:
  ros2 launch go2_navigation navigate.launch.py mode:=avoid goal_x:=2.0 goal_y:=0.0

  # Çoklu waypoint:
  ros2 launch go2_navigation navigate.launch.py mode:=waypoint waypoints:="1.5,0.0;1.5,1.5;0.0,1.5"

Parametreler:
  mode       : goal | avoid | waypoint
  goal_x     : Hedef x (goal / avoid modunda kullanılır)
  goal_y     : Hedef y (goal / avoid modunda kullanılır)
  waypoints  : Nokta listesi  "x1,y1;x2,y2;..." (waypoint modunda)
  loop       : Waypoint'leri döngüye al (true/false)
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
)
from launch.conditions import LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Launch argümanları ─────────────────────────────────────────────
    declare_mode = DeclareLaunchArgument(
        'mode',
        default_value='avoid',
        description='Navigasyon modu: goal | avoid | waypoint',
    )
    declare_goal_x = DeclareLaunchArgument(
        'goal_x', default_value='2.0', description='Hedef X koordinati (metre)')
    declare_goal_y = DeclareLaunchArgument(
        'goal_y', default_value='0.0', description='Hedef Y koordinati (metre)')
    declare_waypoints = DeclareLaunchArgument(
        'waypoints',
        default_value='1.5,0.0;1.5,1.5;0.0,1.5;0.0,0.0',
        description='Waypoint listesi: "x1,y1;x2,y2;..."',
    )
    declare_loop = DeclareLaunchArgument(
        'loop', default_value='false',
        description='Waypoint listesini donguye al (true/false)')

    # ── Gazebo simülasyonunu başlat ────────────────────────────────────
    go2_config_share = get_package_share_directory('go2_config')
    gazebo_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(go2_config_share, 'launch', 'gazebo.launch.py')
        ),
        launch_arguments={
            'use_sim_time': 'true',
            'gui': 'true',
        }.items(),
    )

    # ── goal_controller node (mode:=goal) ─────────────────────────────
    goal_controller_node = Node(
        package='go2_navigation',
        executable='goal_controller',
        name='goal_controller',
        parameters=[{
            'goal_x': LaunchConfiguration('goal_x'),
            'goal_y': LaunchConfiguration('goal_y'),
            'use_sim_time': True,
        }],
        output='screen',
        condition=LaunchConfigurationEquals('mode', 'goal'),
    )

    # ── obstacle_avoider node (mode:=avoid) ───────────────────────────
    obstacle_avoider_node = Node(
        package='go2_navigation',
        executable='obstacle_avoider',
        name='obstacle_avoider',
        parameters=[{
            'goal_x': LaunchConfiguration('goal_x'),
            'goal_y': LaunchConfiguration('goal_y'),
            'front_cone_deg': 60.0,
            'obstacle_threshold_m': 0.8,
            'avoidance_turn_deg': 50.0,
            'avoidance_fwd_dist_m': 0.8,
            'use_sim_time': True,
        }],
        output='screen',
        condition=LaunchConfigurationEquals('mode', 'avoid'),
    )

    # ── waypoint_navigator node (mode:=waypoint) ──────────────────────
    waypoint_navigator_node = Node(
        package='go2_navigation',
        executable='waypoint_navigator',
        name='waypoint_navigator',
        parameters=[{
            'waypoints': LaunchConfiguration('waypoints'),
            'loop': LaunchConfiguration('loop'),
            'use_sim_time': True,
        }],
        output='screen',
        condition=LaunchConfigurationEquals('mode', 'waypoint'),
    )

    return LaunchDescription([
        declare_mode,
        declare_goal_x,
        declare_goal_y,
        declare_waypoints,
        declare_loop,
        gazebo_launch,
        goal_controller_node,
        obstacle_avoider_node,
        waypoint_navigator_node,
    ])
