"""Magnetic-heading recovery without a Gazebo run."""

import math

import pytest

from rov_localization.frames import wrap_angle
from rov_localization.orientation_select import (
    YAW_STD_ABSOLUTE, YAW_STD_COASTING, YawRecovery, nine_axis_is_fresh, replace_yaw)
from rov_localization.frames import rpy_to_quat, quat_to_rpy


def _run(recovery, stamps, yaw6, yaw9, fresh=True, accepted=True):
    outputs = []
    for stamp, first, second in zip(stamps, yaw6, yaw9):
        outputs.append(recovery.update(stamp, first, second, fresh, accepted))
    return outputs


def _steps(outputs):
    jumps = []
    for previous, current in zip(outputs, outputs[1:]):
        jumps.append(abs(wrap_angle(current[0] - previous[0])))
    return jumps


def test_dropout_keeps_following_the_gyro_and_does_not_snap_back():
    recovery = YawRecovery()
    aligned = _run(
        recovery, [i * 0.02 for i in range(40)], [0.2] * 40, [0.2] * 40)
    assert aligned[-1][2] == 'NINE_AXIS'
    coast = []
    yaw6 = 0.2
    for index in range(20):
        yaw6 += 0.01
        coast.append(recovery.update(0.80 + index * 0.02, yaw6, None, False, False))
    assert all(item[2] == 'SIX_AXIS' and item[1] == YAW_STD_COASTING for item in coast)
    assert coast[-1][0] == pytest.approx(0.4, abs=1e-9)
    assert max(_steps(coast)) < 0.02


def test_a_fast_nine_axis_transient_is_ignored_until_it_reconverges():
    recovery = YawRecovery()
    transient = []
    yaw9 = 0.40
    for index in range(40):
        yaw9 -= 0.01
        transient.append(recovery.update(index * 0.02, 0.0, yaw9, True, True))
    assert all(item[2] == 'SIX_AXIS' and item[1] == YAW_STD_COASTING for item in transient)
    assert max(abs(item[0]) for item in transient) < 0.10
    outputs = _run(
        recovery,
        [0.80 + i * 0.02 for i in range(40)],
        [0.0] * 40,
        [yaw9] * 40)
    assert outputs[-1][2] == 'NINE_AXIS'
    assert outputs[-1][0] == pytest.approx(yaw9, abs=0.02)
    assert max(_steps(outputs)) <= 0.08


def test_reconvergence_returns_to_the_magnetic_heading():
    recovery = YawRecovery()
    _run(recovery, [i * 0.02 for i in range(5)], [0.0] * 5, [0.0] * 5)
    yaw9 = 0.40
    for index in range(40):
        yaw9 -= 0.01
        recovery.update(0.10 + index * 0.02, 0.0, yaw9, True, True)
    settled_yaw9 = yaw9
    outputs = _run(
        recovery,
        [0.90 + i * 0.02 for i in range(40)],
        [0.0] * 40,
        [settled_yaw9] * 40)
    assert outputs[-1][2] == 'NINE_AXIS'
    assert outputs[-1][1] == YAW_STD_ABSOLUTE
    assert outputs[-1][0] == pytest.approx(settled_yaw9, abs=0.02)
    assert max(_steps(outputs)) <= 0.08


def test_a_settled_disagreement_is_corrected_continuously():
    recovery = YawRecovery()
    stamps = [i * 0.02 for i in range(400)]
    outputs = _run(recovery, stamps, [0.0] * 400, [0.40] * 400)
    assert outputs[0][2] == 'SIX_AXIS'
    assert outputs[-1][2] == 'NINE_AXIS'
    assert outputs[-1][0] == pytest.approx(0.40, abs=0.02)
    assert max(_steps(outputs)) <= 0.08
    assert any(item[2] == 'RECOVERING' for item in outputs)


def test_heading_wraps_across_pi_on_the_short_path():
    recovery = YawRecovery()
    yaw6 = math.pi - 0.05
    yaw9 = -math.pi + 0.20
    outputs = _run(recovery, [i * 0.02 for i in range(400)], [yaw6] * 400, [yaw9] * 400)
    assert outputs[-1][0] == pytest.approx(wrap_angle(yaw9), abs=0.02)
    assert max(_steps(outputs)) <= 0.08
    assert all(abs(item[0]) > 2.0 for item in outputs)


def test_nine_axis_freshness_follows_the_gyro_stamp():
    assert nine_axis_is_fresh(10.061, 10.061, 0.05)
    assert nine_axis_is_fresh(10.061, 10.040, 0.05)
    assert nine_axis_is_fresh(10.0, 10.04, 0.05)
    assert not nine_axis_is_fresh(10.061, 10.000, 0.05)
    assert not nine_axis_is_fresh(10.0, 1.0e9, 0.05)
    assert not nine_axis_is_fresh(10.0, None, 0.05)


def test_small_heading_chatter_does_not_block_recovery():
    recovery = YawRecovery()
    outputs = []
    for index in range(80):
        yaw9 = 0.004 if index % 2 else -0.004
        outputs.append(recovery.update(index * 0.02, 0.0, yaw9, True, True))
    assert outputs[10][2] == 'SIX_AXIS'
    assert outputs[-1][2] == 'NINE_AXIS'
    assert outputs[-1][1] == YAW_STD_ABSOLUTE
    assert max(_steps(outputs)) <= 0.08
    swinging = []
    for index in range(25):
        swinging.append(recovery.update(2.0 + index * 0.02, 0.0, 0.20 * index / 24.0, True, True))
    assert swinging[-1][2] == 'SIX_AXIS'
    assert max(abs(item[0]) for item in swinging) < 0.10


def test_roll_and_pitch_stay_with_the_six_axis_quaternion():
    quaternion = replace_yaw(rpy_to_quat(0.1, -0.2, 0.3), 1.2)
    roll, pitch, yaw = quat_to_rpy(*quaternion)
    assert (roll, pitch, yaw) == pytest.approx((0.1, -0.2, 1.2))
