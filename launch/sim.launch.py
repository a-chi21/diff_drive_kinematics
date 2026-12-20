# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Launch the kinematics node with fake wheels and optionally RViz."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Start diff_drive_kinematics, wheel_sim and RViz (rviz:=true)."""
    rviz_config = os.path.join(
        get_package_share_directory('diff_drive_kinematics'), 'rviz', 'sim.rviz')
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Start RViz if true'),
        Node(package='diff_drive_kinematics', executable='diff_drive_kinematics',
             parameters=[{'wheel_radius': 0.1, 'wheel_separation': 0.4,
                          'publish_tf': True}]),
        Node(package='diff_drive_kinematics', executable='wheel_sim'),
        Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config],
             condition=IfCondition(LaunchConfiguration('rviz'))),
    ])
