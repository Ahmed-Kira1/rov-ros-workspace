"""Sensor-dropout rules without Gazebo.

The IMU limit stays 0.05 s and the pressure limit stays 0.15 s. A stream that
stops is stale even when the IMU stamp and the pressure stamp are still equal,
and an advancing prediction time is not one of those stamps.
"""

import pytest

from rov_localization.health import ERROR, HEADING_COASTING, NOMINAL, HealthGate
from rov_localization.orientation_select import YAW_STD_ABSOLUTE, YAW_STD_COASTING, YawRecovery


def _freshen(gate, start, end, step=0.01):
    count = int(round((end - start) / step))
    report = None
    for index in range(count + 1):
        stamp = start + index * step
        gate.note_imu(stamp)
        gate.note_pressure(stamp)
        report = gate.update(stamp)
    return report


def _first_withhold(gate, frozen, note, step=0.01, horizon=1.0):
    count = int(round(horizon / step))
    for index in range(1, count + 1):
        stamp = frozen + index * step
        note(stamp)
        report = gate.update(stamp)
        if not report['publish']:
            return stamp - frozen, report
    return None, gate.update(frozen + horizon)


def test_imu_dropout_withholds_while_pressure_keeps_arriving():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['publish'] is True
    detected, report = _first_withhold(
        gate, 0.50, lambda stamp: gate.note_pressure(stamp))
    assert gate.imu_timeout < detected < gate.imu_timeout + 0.02
    assert report['level'] == ERROR
    assert report['imu_age'] > gate.imu_timeout
    assert report['pressure_age'] == pytest.approx(0.0, abs=1e-6)
    assert gate.imu_timeout == 0.05


def test_pressure_dropout_uses_its_own_limit():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['publish'] is True
    detected, report = _first_withhold(
        gate, 0.50, lambda stamp: gate.note_imu(stamp))
    assert gate.pressure_timeout < detected < gate.pressure_timeout + 0.02
    assert report['level'] == ERROR
    assert report['pressure_age'] > gate.pressure_timeout
    assert report['imu_age'] == pytest.approx(0.0, abs=1e-6)
    assert gate.pressure_timeout == 0.15


def test_equal_frozen_stamps_do_not_count_as_a_live_stream():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['publish'] is True
    frozen = 0.50
    gate.note_imu(frozen)
    gate.note_pressure(frozen)
    report = gate.update(frozen + 0.06)
    assert gate.imu_stamp == gate.pressure_stamp
    assert report['publish'] is False
    assert report['level'] == ERROR
    assert report['imu_age'] == pytest.approx(0.06)


def test_repeating_the_same_stamp_does_not_refresh_a_stopped_stream():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['publish'] is True
    for now in (0.56, 0.62, 0.70):
        gate.note_imu(0.50)
        gate.note_pressure(0.50)
        report = gate.update(now)
        assert report['publish'] is False
        assert report['level'] == ERROR


def test_both_sensors_drop_and_recovery_waits_the_full_interval():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['publish'] is True
    assert gate.update(0.56)['publish'] is False
    resumed = _freshen(gate, 1.00, 1.49)
    assert resumed['publish'] is False
    assert resumed['level'] == ERROR
    ready = gate.update(1.50)
    assert ready['publish'] is True
    assert ready['level'] == NOMINAL
    gate.note_imu(1.50)
    gate.note_pressure(1.50)
    assert gate.update(1.56)['publish'] is False
    assert _freshen(gate, 2.00, 2.49)['publish'] is False
    assert gate.update(2.50)['publish'] is True


def test_magnetometer_loss_coasts_without_dropping_depth_and_attitude():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    assert _freshen(gate, 0.0, 0.50)['level'] == NOMINAL
    gate.note_magnetometer(False)
    coast = _freshen(gate, 0.51, 1.00)
    assert coast['publish'] is True
    assert coast['level'] == HEADING_COASTING
    recovery = YawRecovery()
    yaw, std, mode = recovery.update(1.00, 0.40, None, False, False)
    assert mode == 'SIX_AXIS'
    assert std == YAW_STD_COASTING
    assert yaw == pytest.approx(0.40)
    held = []
    for index in range(40):
        held.append(recovery.update(1.02 + index * 0.02, 0.40, 0.40, True, True))
    assert held[-1][2] == 'NINE_AXIS'
    assert held[-1][1] == YAW_STD_ABSOLUTE
    gate.note_magnetometer(True)
    assert gate.update(1.00)['level'] == NOMINAL


def test_a_coarse_clock_does_not_drop_a_stream_that_is_keeping_up():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_magnetometer(True)
    now = 0.0
    for _ in range(10):
        now += 0.10
        gate.note_imu(now - 0.01)
        gate.note_pressure(now - 0.01)
        report = gate.update(now)
    assert report['publish'] is True
    assert report['level'] == NOMINAL
    assert report['imu_age'] == pytest.approx(0.01)
    stopped = gate.update(now + 0.10)
    assert stopped['publish'] is False
    assert stopped['imu_age'] == pytest.approx(0.11)
