"""Gazebo-free checks for the sensor math, health rule, and EKF configuration."""

import math

import numpy as np
import pytest
import yaml

from rov_localization.evaluation import (
    ESTIMATE_PAIR_WINDOW, HorizontalDrift, ScorePairer, attitude_errors, depth_error,
    error_row, matched_error_delta)
from rov_localization.frames import (operational_body_velocity, quat_to_rpy, rotation_matrix,
                                     rpy_to_quat, vertical_rate)
from rov_localization.health import ERROR, HEADING_COASTING, NOMINAL, HealthGate
from rov_localization.imu_model import SensorSynthesizer
from rov_localization.magnetic import MagneticMonitor
from rov_localization.orientation_select import YAW_STD_COASTING, YawRecovery, orientation_covariance
from rov_localization.pressure import depth_m, depth_variance, pressure_pa, vertical_position
from rov_localization.timeline import (
    IMU_MEASUREMENT_LIMIT, PRESSURE_MEASUREMENT_LIMIT, SAME_CLOCK_LIMIT, SimTimeline)

G = 9.80665
RHO = 1000.0
P_ATM = 101325.0
FIELD = (50e-6, 0.0, 0.0)
LEVEL = (0.0, 0.0, G)


def test_pressure_round_trip_and_calibration_mismatch():
    pressure = pressure_pa(8.0, P_ATM, RHO, G)
    assert depth_m(pressure, P_ATM, RHO, G) == pytest.approx(8.0)
    assert vertical_position(8.0, 0.0) == pytest.approx(-8.0)
    biased = pressure_pa(8.0, P_ATM, RHO, G, bias=500.0)
    assert depth_m(biased, P_ATM, RHO, G) == pytest.approx(8.0 + 500.0 / (RHO * G))
    seawater = depth_m(pressure, P_ATM, 1025.0, G)
    assert seawater < 8.0
    assert depth_variance((RHO * G) ** 2, RHO, G) == pytest.approx(1.0)


def test_rest_and_yawed_sensor_model_does_not_emit_orientation():
    level = rpy_to_quat(0.0, 0.0, 0.0)
    synth = SensorSynthesizer(pressure_noise=0.0, gyro_noise=0.0, accel_noise=0.0,
                              mag_noise=0.0, magnetic_field=FIELD, g=G, rho=RHO, p_atm=P_ATM)
    sample = synth.synthesize(0.0, (0.0, 0.0, -8.0), level, (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 'world')
    assert sample['specific_force'][2] == pytest.approx(G)
    assert sample['magnetic_field'][0] == pytest.approx(FIELD[0])
    assert sample['pressure'] == pytest.approx(P_ATM + RHO * G * 8.0)
    yawed = rpy_to_quat(0.0, 0.0, math.pi / 2.0)
    turned = SensorSynthesizer(pressure_noise=0.0, gyro_noise=0.0, accel_noise=0.0, mag_noise=0.0,
                               magnetic_field=FIELD, g=G)
    sample = turned.synthesize(1.0, (0.0, 0.0, -8.0), yawed, (0.0, 0.0, 0.0), (0.0, 0.0, 0.2), 'world')
    rotation = rotation_matrix(*yawed)
    assert np.allclose(sample['magnetic_field'], rotation.T @ np.array(FIELD))
    assert np.allclose(sample['gyro'], rotation.T @ np.array([0.0, 0.0, 0.2]))


def test_operational_twist_keeps_only_vertical_motion():
    quaternion = rpy_to_quat(0.1, -0.2, 0.4)
    body = operational_body_velocity(quaternion, 0.3)
    roll, pitch, _yaw = quat_to_rpy(*quaternion)
    assert vertical_rate(roll, pitch, *body) == pytest.approx(0.3)
    world = rotation_matrix(*quaternion) @ body
    assert world[0] == pytest.approx(0.0, abs=1e-12)
    assert world[1] == pytest.approx(0.0, abs=1e-12)
    assert world[2] == pytest.approx(0.3)


def test_magnetic_gate_accepts_after_recovery_and_rejects_a_disturbance():
    gate = MagneticMonitor(FIELD, reject_after=0.20, recover_after=0.50, g=G)
    status, forward = gate.update(0.0, FIELD, LEVEL)
    assert status == 'REJECTED' and forward
    for stamp in (0.10, 0.20, 0.30, 0.40):
        status, forward = gate.update(stamp, FIELD, LEVEL)
        assert forward
    status, forward = gate.update(0.50, FIELD, LEVEL)
    assert status == 'ACCEPTED' and forward
    status, forward = gate.update(0.60, (75e-6, 0.0, 0.0), LEVEL)
    assert status == 'ACCEPTED' and not forward
    status, forward = gate.update(0.80, (75e-6, 0.0, 0.0), LEVEL)
    assert status == 'REJECTED' and not forward
    assert gate.timeout(1.10) == 'REJECTED'
    assert not gate.sample_ok((0.0, 0.0, -FIELD[0]), LEVEL)
    roll = rpy_to_quat(0.4, 0.0, 0.0)
    rotation = rotation_matrix(*roll)
    assert gate.sample_ok(rotation.T @ np.array(FIELD), rotation.T @ np.array(LEVEL))


def test_health_gate_hides_a_fresh_prediction_during_sensor_loss():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_imu(0.0)
    gate.note_pressure(0.0)
    gate.note_magnetometer(True)
    assert gate.update(0.0)['publish'] is False
    assert gate.update(0.0)['level'] == ERROR
    gate.note_imu(0.50)
    gate.note_pressure(0.50)
    ready = gate.update(0.50)
    assert ready['publish'] and ready['level'] == NOMINAL
    lost = gate.update(0.56)
    assert lost['publish'] is False and lost['level'] == ERROR
    gate.note_imu(1.0)
    gate.note_pressure(1.0)
    assert gate.update(1.0)['publish'] is False
    gate.note_imu(1.50)
    gate.note_pressure(1.50)
    assert gate.update(1.50)['publish'] is True
    gate.note_magnetometer(False)
    gate.note_imu(2.0)
    gate.note_pressure(2.0)
    coasting = gate.update(2.0)
    assert coasting['publish'] and coasting['level'] == HEADING_COASTING


def test_orientation_selection_does_not_copy_a_distant_nine_axis_yaw():
    recovery = YawRecovery()
    yaw, std, mode = recovery.update(0.0, 0.3, 1.2, True, True)
    assert mode == 'SIX_AXIS' and std == YAW_STD_COASTING
    assert yaw == pytest.approx(0.3)
    assert orientation_covariance(std)[8] == pytest.approx(std * std)


def test_health_gate_rejects_a_stamp_from_another_clock():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_imu(1.0e9)
    gate.note_pressure(0.0)
    gate.note_magnetometer(True)
    assert math.isinf(gate.update(0.0)['imu_age'])
    assert gate.update(0.0)['publish'] is False
    gate.note_imu(0.02)
    gate.note_pressure(0.02)
    early = gate.update(0.0)
    assert early['imu_age'] == pytest.approx(-0.02)
    assert early['publish'] is False


def test_health_gate_keeps_stale_limits_when_the_clock_lags_the_stamp():
    gate = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    gate.note_imu(0.061)
    gate.note_pressure(0.061)
    gate.note_magnetometer(True)
    ahead = gate.update(0.0)
    assert ahead['imu_age'] == pytest.approx(-0.061)
    assert ahead['pressure_age'] == pytest.approx(-0.061)
    assert ahead['publish'] is False
    gate.note_imu(0.561)
    gate.note_pressure(0.561)
    assert gate.update(0.50)['publish'] is True
    lost_imu = gate.update(0.620)
    assert lost_imu['publish'] is False
    assert lost_imu['imu_age'] == pytest.approx(0.059)
    assert lost_imu['pressure_age'] == pytest.approx(0.059)

    pressure = HealthGate(imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50)
    pressure.note_imu(1.0)
    pressure.note_pressure(1.0)
    pressure.note_magnetometer(True)
    assert pressure.update(1.0)['publish'] is False
    pressure.note_imu(1.50)
    pressure.note_pressure(1.50)
    assert pressure.update(1.50)['publish'] is True
    pressure.note_imu(1.60)
    held = pressure.update(1.60)
    assert held['pressure_age'] == pytest.approx(0.10)
    assert held['publish'] is True
    pressure.note_imu(1.66)
    stale_pressure = pressure.update(1.66)
    assert stale_pressure['pressure_age'] == pytest.approx(0.16)
    assert stale_pressure['publish'] is False


def test_clock_receipt_offset_is_not_the_imu_freshness_limit():
    assert IMU_MEASUREMENT_LIMIT == 0.05
    assert PRESSURE_MEASUREMENT_LIMIT == 0.15
    assert SAME_CLOCK_LIMIT == 0.20
    timeline = SimTimeline('/rov/odometry/ground_truth')
    timeline.note('/rov/odometry/ground_truth', 10.000, now=9.910)
    timeline.note('/rov/sensors/imu_6axis', 10.000, now=10.148)
    timeline.note('/rov/sensors/pressure', 10.000, now=9.908)
    assert timeline.clock_outliers() == {}
    assert timeline.worst_clock_offset['/rov/sensors/imu_6axis'] == pytest.approx(0.148)
    assert timeline.measurement_outliers(
        ['/rov/sensors/imu_6axis'], IMU_MEASUREMENT_LIMIT) == {}
    assert timeline.measurement_outliers(
        ['/rov/sensors/pressure'], PRESSURE_MEASUREMENT_LIMIT) == {}
    wall = SimTimeline('/rov/odometry/ground_truth')
    wall.note('/rov/odometry/ground_truth', 10.0, now=10.0)
    wall.note('/rov/sensors/imu_6axis', 1.0e9, now=10.0)
    assert '/rov/sensors/imu_6axis' in wall.clock_outliers()
    assert '/rov/sensors/imu_6axis' in wall.measurement_outliers(
        ['/rov/sensors/imu_6axis'], IMU_MEASUREMENT_LIMIT)


def test_measurement_limits_stay_tighter_than_a_coarse_clock():
    timeline = SimTimeline('/rov/odometry/ground_truth')
    timeline.note('/rov/odometry/ground_truth', 5.0, now=5.0)
    timeline.note('/rov/sensors/pressure', 4.90, now=5.0)
    timeline.note('/rov/sensors/imu_6axis', 4.94, now=5.0)
    assert timeline.measurement_outliers(
        ['/rov/sensors/pressure'], PRESSURE_MEASUREMENT_LIMIT) == {}
    assert '/rov/sensors/imu_6axis' in timeline.measurement_outliers(
        ['/rov/sensors/imu_6axis'], IMU_MEASUREMENT_LIMIT)
    stale = SimTimeline('/rov/odometry/ground_truth')
    stale.note('/rov/odometry/ground_truth', 5.0, now=5.0)
    stale.note('/rov/sensors/pressure', 4.84, now=5.0)
    assert '/rov/sensors/pressure' in stale.measurement_outliers(
        ['/rov/sensors/pressure'], PRESSURE_MEASUREMENT_LIMIT)
    assert math.isinf(stale.measurement_outliers(
        ['/rov/sensors/imu_6axis'], IMU_MEASUREMENT_LIMIT)['/rov/sensors/imu_6axis'])


def test_evaluator_pair_rejects_a_different_simulation_time():
    initial = error_row(7.9878, 0.0, 0.0, 0.0, 0.0, 1.5, 1.5)
    assert matched_error_delta((0.012, 0.0, 0.0, 0.0), initial, 5.0, 5.0) is None
    assert matched_error_delta((0.012, 0.0, 0.0, 0.0), initial[:7], 5.0, 5.0) is None
    other_truth = error_row(0.012, 0.0, 0.0, 0.0, 0.0, 5.0, 2.0)
    assert matched_error_delta((0.012, 0.0, 0.0, 0.0), other_truth, 5.0, 5.0) is None
    same = error_row(0.020, 0.001, -0.002, 0.003, 0.0, 5.0, 4.98)
    delta = matched_error_delta((0.012, 0.001, -0.002, 0.003), same, 5.0, 5.0)
    assert delta[0] == pytest.approx(-0.008)
    assert delta[1:] == pytest.approx((0.0, 0.0, 0.0))
    genuine = error_row(0.050, 0.0, 0.0, 0.0, 0.0, 5.0, 5.0)
    assert matched_error_delta((0.0, 0.0, 0.0, 0.0), genuine, 5.0, 5.0)[0] == pytest.approx(-0.050)
    assert ESTIMATE_PAIR_WINDOW <= 1.0e-4
    pairer = ScorePairer()
    pairer.add_published(initial)
    pairer.add_local((0.012, 0.0, 0.0, 0.0), 5.0, 5.0)
    assert pairer.mismatches == []
    pairer.add_published(error_row(0.020, 0.0, 0.0, 0.0, 0.0, 5.0, 5.0))
    assert pairer.mismatches[0][0] == pytest.approx(-0.008)
    late = ScorePairer()
    late.add_local((0.0, 0.0, 0.0, 0.0), 5.0, 5.0)
    late.add_published(initial)
    assert late.mismatches == []
    late.add_published(genuine)
    assert late.mismatches[0][0] == pytest.approx(-0.050)
    assert late.dropped == 0


def test_horizontal_drift_removes_the_initial_offset_and_is_not_a_gate():
    drift = HorizontalDrift()
    assert drift.update((0.0, 0.0), (5.0, 1.0)) == 0.0
    assert drift.update((0.0, 0.0), (6.0, 1.0)) == pytest.approx(1.0)
    assert depth_error(-8.1, -8.0) == pytest.approx(0.1)
    roll, pitch, yaw = attitude_errors(rpy_to_quat(0.0, 0.0, 0.2), rpy_to_quat(0.0, 0.0, 0.0))
    assert yaw == pytest.approx(0.2)
    assert roll == pitch == pytest.approx(0.0)


def test_ekf_configuration_measures_depth_and_attitude_only():
    path = __file__.replace('test/test_foundation.py', 'config/ekf.yaml')
    with open(path, encoding='utf-8') as handle:
        params = yaml.safe_load(handle)['ekf_filter_node']['ros__parameters']
    assert params['world_frame'] == 'odom'
    assert params['base_link_frame'] == 'base_link'
    assert params['imu0'] == '/rov/sensors/imu_orientation'
    assert params['pose0'] == '/rov/sensors/depth_pose'
    assert params['imu0_relative'] is False
    assert params['pose0_relative'] is False
    assert params['imu0_config'][0:3] == [False, False, False]
    assert params['imu0_config'][3:6] == [True, True, True]
    assert params['imu0_config'][9:12] == [True, True, True]
    assert params['imu0_config'][12:15] == [False, False, False]
    assert params['pose0_config'] == [False, False, True] + [False] * 12
    assert 'imu0_orientation_covariance' not in params
    assert 'ground_truth' not in yaml.safe_dump(params)
    initial = params['initial_estimate_covariance']
    assert initial[0] >= 100.0 and initial[16] >= 100.0
