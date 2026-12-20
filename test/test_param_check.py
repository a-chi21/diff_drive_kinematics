# SPDX-FileCopyrightText: 2026 Kaifuchi Mao
# SPDX-License-Identifier: BSD-3-Clause
"""Unit tests for parameter validation."""

from diff_drive_kinematics.diff_drive_node import check_param


def test_number_accepts_int():
    """Check an integer is converted to float."""
    assert check_param('wheel_radius', 1) == (1.0, '')


def test_reject_non_positive():
    """Check non-positive values are rejected for positive parameters."""
    assert check_param('wheel_radius', 0.0)[1] != ''
    assert check_param('publish_rate', -1.0)[1] != ''


def test_max_speed_allows_zero():
    """Check max_wheel_speed accepts zero (no limit)."""
    assert check_param('max_wheel_speed', 0.0) == (0.0, '')


def test_reject_wrong_value():
    """Check wrong types and non-finite values are rejected."""
    assert check_param('wheel_radius', 'abc')[1] != ''
    assert check_param('wheel_radius', True)[1] != ''
    assert check_param('wheel_radius', float('nan'))[1] != ''
    assert check_param('left_joint', '')[1] != ''


def test_unknown_parameter_passes():
    """Check parameters not handled by this node are accepted."""
    assert check_param('use_sim_time', True) == (True, '')


def test_bool_param():
    """Check publish_tf accepts only bool."""
    assert check_param('publish_tf', True) == (True, '')
    assert check_param('publish_tf', 'yes')[1] != ''
