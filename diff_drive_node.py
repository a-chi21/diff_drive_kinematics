# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Node converting cmd_vel to wheel speeds and wheel angles to odometry."""

import math

from diff_drive_kinematics.kinematics import (integrate_pose, scale_to_limit,
                                              twist_to_wheels, wheels_to_motion)
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger


class DiffDriveKinematics(Node):
    """Convert between robot velocity and wheel motion."""

    def __init__(self):
        super().__init__('diff_drive_kinematics')
        self.radius = self.float_param('wheel_radius', 0.05)
        self.separation = self.float_param('wheel_separation', 0.3)
        self.max_speed = self.float_param('max_wheel_speed', 0.0)
        rate = self.float_param('publish_rate', 20.0)
        self.left_joint = self.declare_parameter('left_joint', 'left_wheel_joint').value
        self.right_joint = self.declare_parameter('right_joint', 'right_wheel_joint').value
        self.frame_id = self.declare_parameter('frame_id', 'odom').value
        self.child_frame_id = self.declare_parameter('child_frame_id', 'base_link').value

        for name, value in (('wheel_radius', self.radius),
                            ('wheel_separation', self.separation),
                            ('publish_rate', rate)):
            if not (math.isfinite(value) and value > 0.0):
                raise ValueError(f'{name} must be a positive number: {value}')

        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0
        self.prev = None  # (left angle, right angle, time)

        self.wheel_pub = self.create_publisher(Float64MultiArray, 'wheel_cmd', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.create_service(Trigger, 'reset_odom', self.on_reset)
        self.create_timer(1.0 / rate, self.publish_odom)
