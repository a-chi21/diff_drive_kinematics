# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Node converting cmd_vel to wheel speeds and wheel angles to odometry."""

import math

from diff_drive_kinematics.kinematics import (integrate_pose, scale_to_limit,
                                              twist_to_wheels, wheels_to_motion)
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import ParameterDescriptor, SetParametersResult
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger
from tf2_ros import TransformBroadcaster

# parameter name -> attribute name
NUMBER_PARAMS = {'wheel_radius': 'radius', 'wheel_separation': 'separation',
                 'max_wheel_speed': 'max_speed', 'publish_rate': 'rate'}
STRING_PARAMS = {'left_joint': 'left_joint', 'right_joint': 'right_joint',
                 'frame_id': 'frame_id', 'child_frame_id': 'child_frame_id'}
BOOL_PARAMS = {'publish_tf': 'publish_tf'}
ATTRS = {**NUMBER_PARAMS, **STRING_PARAMS, **BOOL_PARAMS}

POSITIVE_PARAMS = ('wheel_radius', 'wheel_separation', 'publish_rate')
DEFAULTS = {'wheel_radius': 0.05, 'wheel_separation': 0.3,
            'max_wheel_speed': 0.0, 'publish_rate': 20.0,
            'left_joint': 'left_wheel_joint', 'right_joint': 'right_wheel_joint',
            'frame_id': 'odom', 'child_frame_id': 'base_link',
            'publish_tf': False}


def check_param(name, value):
    """Validate a parameter value and return (converted value, error message)."""
    if name in NUMBER_PARAMS:
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            return None, f'{name} must be a number'
        value = float(value)
        if not math.isfinite(value):
            return None, f'{name} must be finite'
        if name in POSITIVE_PARAMS and value <= 0.0:
            return None, f'{name} must be positive'
        return value, ''
    if name in STRING_PARAMS:
        if not isinstance(value, str) or value == '':
            return None, f'{name} must be a non-empty string'
        return value, ''
    if name in BOOL_PARAMS:
        if not isinstance(value, bool):
            return None, f'{name} must be a bool'
        return value, ''
    return value, ''


class DiffDriveKinematics(Node):
    """Convert between robot velocity and wheel motion."""

    def __init__(self):
        super().__init__('diff_drive_kinematics')
        for name, default in DEFAULTS.items():
            desc = ParameterDescriptor(dynamic_typing=name in NUMBER_PARAMS)
            value, error = check_param(name, self.declare_parameter(name, default, desc).value)
            if error:
                raise ValueError(error)
            setattr(self, ATTRS[name], value)

        self.x = self.y = self.theta = 0.0
        self.v = self.w = 0.0
        self.prev = None  # (left angle, right angle, time)

        self.wheel_pub = self.create_publisher(Float64MultiArray, 'wheel_cmd', 10)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd_vel, 10)
        self.create_subscription(JointState, 'joint_states', self.on_joint_states, 10)
        self.create_service(Trigger, 'reset_odom', self.on_reset)
        self.timer = self.create_timer(1.0 / self.rate, self.publish_odom)
        self.add_on_set_parameters_callback(self.on_set_parameters)

    def on_set_parameters(self, params):
        """Validate and apply parameters changed at runtime."""
        values = {}
        for p in params:
            value, error = check_param(p.name, p.value)
            if error:
                return SetParametersResult(successful=False, reason=error)
            values[p.name] = value

        for name, value in values.items():
            if name not in ATTRS:
                continue
            setattr(self, ATTRS[name], value)
            self.get_logger().info(f'{name} = {value}')
            if name == 'publish_rate':
                self.timer.cancel()
                self.destroy_timer(self.timer)
                self.timer = self.create_timer(1.0 / value, self.publish_odom)
            if name in ('left_joint', 'right_joint'):
                self.prev = None  # take a new reference angle
        return SetParametersResult(successful=True)

    def on_cmd_vel(self, msg):
        """Publish wheel angular velocities [left, right] in rad/s."""
        v, w = msg.linear.x, msg.angular.z
        if not (math.isfinite(v) and math.isfinite(w)):
            self.get_logger().warn('ignored non-finite cmd_vel', throttle_duration_sec=1.0)
            return
        left, right = twist_to_wheels(v, w, self.radius, self.separation)
        out = Float64MultiArray()
        out.data = list(scale_to_limit(left, right, self.max_speed))
        self.wheel_pub.publish(out)

    def on_joint_states(self, msg):
        """Integrate wheel rotation into the robot pose."""
        try:
            left = msg.position[msg.name.index(self.left_joint)]
            right = msg.position[msg.name.index(self.right_joint)]
        except (ValueError, IndexError):
            return  # message without the wheel joints
        if not (math.isfinite(left) and math.isfinite(right)):
            self.get_logger().warn('ignored non-finite joint position',
                                   throttle_duration_sec=1.0)
            return

        now = self.get_clock().now()
        if self.prev is not None:
            p_left, p_right, p_time = self.prev
            ds, dth = wheels_to_motion(left - p_left, right - p_right,
                                       self.radius, self.separation)
            self.x, self.y, self.theta = integrate_pose(
                self.x, self.y, self.theta, ds, dth)
            dt = (now - p_time).nanoseconds * 1e-9
            if dt > 0.0:
                self.v, self.w = ds / dt, dth / dt
        self.prev = (left, right, now)

    def publish_odom(self):
        """Publish odometry periodically."""
        now = self.get_clock().now()
        if self.prev is None or (now - self.prev[2]).nanoseconds > 5e8:
            self.v = self.w = 0.0  # no wheel data for 0.5 s

        msg = Odometry()
        msg.header.stamp = now.to_msg()
        msg.header.frame_id = self.frame_id
        msg.child_frame_id = self.child_frame_id
        msg.pose.pose.position.x = self.x
        msg.pose.pose.position.y = self.y
        msg.pose.pose.orientation.z = math.sin(self.theta / 2.0)
        msg.pose.pose.orientation.w = math.cos(self.theta / 2.0)
        msg.twist.twist.linear.x = self.v
        msg.twist.twist.angular.z = self.w
        self.odom_pub.publish(msg)

        if self.publish_tf:
            t = TransformStamped()
            t.header = msg.header
            t.child_frame_id = self.child_frame_id
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = msg.pose.pose.orientation
            self.tf_broadcaster.sendTransform(t)

    def on_reset(self, request, response):
        """Reset the pose to the origin."""
        self.x = self.y = self.theta = 0.0
        response.success = True
        response.message = 'odometry reset'
        return response


def main():
    """Run the node."""
    rclpy.init()
    try:
        node = DiffDriveKinematics()
    except ValueError as e:
        rclpy.logging.get_logger('diff_drive_kinematics').error(str(e))
        rclpy.try_shutdown()
        return 1

    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
