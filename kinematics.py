# SPDX-FileCopyrightText: 2026 Your Name
# SPDX-License-Identifier: BSD-3-Clause
"""Kinematics of a differential drive robot (ROS independent)."""

import math


def twist_to_wheels(v, w, radius, separation):
    """Convert body velocity [m/s, rad/s] to wheel angular velocity [rad/s]."""
    left = (v - w * separation / 2.0) / radius
    right = (v + w * separation / 2.0) / radius
    return left, right


def scale_to_limit(left, right, max_speed):
    """Scale both wheel speeds so that neither exceeds max_speed.

    The ratio between left and right is kept, so the turning radius
    does not change. max_speed <= 0 means no limit.
    """
    peak = max(abs(left), abs(right))
    if max_speed <= 0.0 or peak <= max_speed:
        return left, right
    k = max_speed / peak
    return left * k, right * k


def wheels_to_motion(d_left, d_right, radius, separation):
    """Convert wheel rotation increments [rad] to travel [m] and turn [rad]."""
    s_left = d_left * radius
    s_right = d_right * radius
    return (s_left + s_right) / 2.0, (s_right - s_left) / separation
