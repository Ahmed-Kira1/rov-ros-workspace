"""Frame conventions: ZYX Euler angles, body/world rotation, rates, wrap."""

import math

import numpy as np
import pytest

from rov_control.geometry import (quat_to_rpy, rotation_matrix, rpy_to_quat, tilt_compensation,
                                  vertical_rate, world_to_body, wrap_angle, yaw_rate)


def test_wrap_angle_short_way():
    # 170 deg -> -170 deg is a +20 deg turn, not -340 deg
    err = wrap_angle(math.radians(-170.0) - math.radians(170.0))
    assert err == pytest.approx(math.radians(20.0))
    assert wrap_angle(3 * math.pi) == pytest.approx(math.pi)
    assert wrap_angle(-0.5) == pytest.approx(-0.5)


@pytest.mark.parametrize('rpy', [(0.0, 0.0, 0.0), (0.1, -0.2, 2.5), (-0.3, 0.4, -3.0)])
def test_quat_round_trip(rpy):
    assert quat_to_rpy(*rpy_to_quat(*rpy)) == pytest.approx(rpy)


def test_rotation_yaw_90():
    R = rotation_matrix(*rpy_to_quat(0.0, 0.0, math.pi / 2))
    # body forward points along world +y (nose left of +x is positive yaw)
    assert R @ np.array([1.0, 0, 0]) == pytest.approx([0.0, 1.0, 0.0], abs=1e-12)
    # a world +x velocity is seen as body -y (the vehicle moves to its right)
    assert world_to_body(R, [1.0, 0, 0]) == pytest.approx([0.0, -1.0, 0.0], abs=1e-12)


def test_rotation_matches_euler_formulas():
    roll, pitch, yaw = 0.2, -0.15, 1.1
    R = rotation_matrix(*rpy_to_quat(roll, pitch, yaw))
    v_body = np.array([0.3, -0.1, 0.2])
    assert vertical_rate(roll, pitch, *v_body) == pytest.approx((R @ v_body)[2])
    assert np.allclose(R.T @ R, np.eye(3))


def test_yaw_rate_level_equals_body_r():
    assert yaw_rate(0.0, 0.0, 0.4, 0.7) == pytest.approx(0.7)


def test_tilt_compensation():
    assert tilt_compensation(10.0, 0.0, 0.0) == pytest.approx(10.0)
    assert tilt_compensation(10.0, 0.0, math.radians(20)) == pytest.approx(10.0 / math.cos(math.radians(20)))
    # floored at min_cos
    assert tilt_compensation(10.0, 1.2, 0.0, min_cos=0.7) == pytest.approx(10.0 / 0.7)
