# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Fake wheels: integrate wheel_cmd and publish joint_states."""

import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray


class WheelSim(Node):
    """Simulate two wheels driven by angular velocity commands."""

    def __init__(self):
        super().__init__('wheel_sim')
        self.left_joint = self.declare_parameter('left_joint', 'left_wheel_joint').value
        self.right_joint = self.declare_parameter('right_joint', 'right_wheel_joint').value
        self.speed = [0.0, 0.0]
        self.angle = [0.0, 0.0]
        self.last_cmd = None
        self.last_step = self.get_clock().now()
        self.pub = self.create_publisher(JointState, 'joint_states', 10)
        self.create_subscription(Float64MultiArray, 'wheel_cmd', self.on_cmd, 10)
        self.create_timer(0.02, self.step)

    def on_cmd(self, msg):
        """Store wheel speeds [left, right] in rad/s."""
        if len(msg.data) != 2 or not all(math.isfinite(v) for v in msg.data):
            return
        self.speed = list(msg.data)
        self.last_cmd = self.get_clock().now()

    def step(self):
        """Integrate wheel angles and publish them."""
        now = self.get_clock().now()
        dt = (now - self.last_step).nanoseconds * 1e-9
        self.last_step = now
        if self.last_cmd is None or (now - self.last_cmd).nanoseconds > 5e8:
            self.speed = [0.0, 0.0]  # stop when commands stop for 0.5 s
        self.angle = [a + s * dt for a, s in zip(self.angle, self.speed)]
        js = JointState()
        js.header.stamp = now.to_msg()
        js.name = [self.left_joint, self.right_joint]
        js.position = list(self.angle)
        js.velocity = list(self.speed)
        self.pub.publish(js)


def main():
    """Run the node."""
    rclpy.init()
    node = WheelSim()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0
