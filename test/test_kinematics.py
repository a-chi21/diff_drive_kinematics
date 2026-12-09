# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Unit tests for kinematics."""

import math

from diff_drive_kinematics.kinematics import (integrate_pose, normalize_angle,
                                              scale_to_limit, twist_to_wheels,
                                              wheels_to_motion)
import pytest


def test_straight():
    """Check both wheels rotate equally when going straight."""
    assert twist_to_wheels(0.2, 0.0, 0.1, 0.4) == pytest.approx((2.0, 2.0))


def test_spin():
    """Check wheels rotate oppositely when spinning in place."""
    assert twist_to_wheels(0.0, 1.0, 0.1, 0.4) == pytest.approx((-2.0, 2.0))


def test_round_trip():
    """Check inverse conversion returns the original velocity."""
    left, right = twist_to_wheels(0.3, -0.7, 0.05, 0.3)
    assert wheels_to_motion(left, right, 0.05, 0.3) == pytest.approx((0.3, -0.7))


def test_scale_keeps_ratio():
    """Check scaling keeps the left/right ratio."""
    assert scale_to_limit(4.0, 2.0, 2.0) == pytest.approx((2.0, 1.0))
    assert scale_to_limit(-4.0, 1.0, 2.0) == pytest.approx((-2.0, 0.5))


def test_scale_no_limit():
    """Check values are unchanged under the limit or without a limit."""
    assert scale_to_limit(1.0, -1.0, 2.0) == (1.0, -1.0)
    assert scale_to_limit(10.0, 5.0, 0.0) == (10.0, 5.0)


def test_integrate_straight():
    """Check pose after moving straight."""
    assert integrate_pose(0.0, 0.0, 0.0, 1.0, 0.0) == pytest.approx((1.0, 0.0, 0.0))


def test_integrate_circle():
    """Check the robot returns to the origin after a full circle."""
    x = y = th = 0.0
    n = 100
    for _ in range(n):
        x, y, th = integrate_pose(x, y, th, 2.0 * math.pi * 0.5 / n, 2.0 * math.pi / n)
    assert (x, y) == pytest.approx((0.0, 0.0), abs=1e-9)
    assert abs(math.sin(th)) < 1e-9


def test_normalize_angle():
    """Check angle wrapping."""
    assert normalize_angle(0.5 + 2.0 * math.pi) == pytest.approx(0.5)
    assert normalize_angle(-0.5 - 4.0 * math.pi) == pytest.approx(-0.5)
