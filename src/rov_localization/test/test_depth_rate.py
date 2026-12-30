"""Gazebo-free checks for the controller-facing depth-rate filter."""

import math
from pathlib import Path

import numpy as np
import pytest
import yaml

from rov_localization.depth_rate import DepthRateFilter, stamps_are_synchronized
from rov_localization.frames import (
    operational_body_velocity, quat_to_rpy, rotation_matrix, rpy_to_quat, vertical_rate)


RHO = 1000.0
G = 9.80665
PRESSURE_NOISE = 200.0
DEPTH_VARIANCE = (PRESSURE_NOISE ** 2) / (RHO * G) ** 2
DT = 0.02
DENSITY = 0.01
CONFIG = Path(__file__).resolve().parents[1] / 'config' / 'sensors.yaml'


def _stationary(duration, seed):
    count = int(round(duration / DT))
    noise = np.random.default_rng(seed).normal(0.0, math.sqrt(DEPTH_VARIANCE), count)
    return [index * DT for index in range(count)], noise


def _run(samples, variance=DEPTH_VARIANCE, density=DENSITY):
    filt = DepthRateFilter(density)
    results = []
    for stamp, z in samples:
        results.append(filt.update(stamp, z, variance))
    return filt, results


def test_configured_density_is_the_initial_hypothesis():
    config = yaml.safe_load(CONFIG.read_text(encoding='utf-8'))
    parameters = config['operational_state']['ros__parameters']
    assert parameters['acceleration_spectral_density'] == pytest.approx(DENSITY)
    assert parameters['max_pair_skew'] == pytest.approx(parameters['imu_timeout'])
    assert parameters['imu_timeout'] == pytest.approx(0.05)
    assert parameters['pressure_timeout'] == pytest.approx(0.15)


def test_initialization_uses_the_measurement_and_zero_rate():
    filt = DepthRateFilter(DENSITY)
    result = filt.update(1.0, -8.0, DEPTH_VARIANCE)
    assert result.accepted and result.reason == 'initialized'
    assert result.z == pytest.approx(-8.0)
    assert result.vertical_rate == pytest.approx(0.0)
    assert result.covariance[0][0] == pytest.approx(DEPTH_VARIANCE)
    assert result.covariance[1][1] == pytest.approx(1.0)
    assert result.covariance[0][1] == pytest.approx(0.0)


def test_repeated_and_reversed_stamps_do_not_change_the_filter():
    filt = DepthRateFilter(DENSITY)
    filt.update(1.0, -8.0, DEPTH_VARIANCE)
    updated = filt.update(1.02, -8.01, DEPTH_VARIANCE)
    before = (updated.z, updated.vertical_rate, updated.covariance)
    repeated = filt.update(1.02, -7.0, DEPTH_VARIANCE)
    assert repeated.accepted is False and repeated.reason == 'repeated_stamp'
    assert (filt.z, filt.vertical_rate, filt.covariance) == before
    late = filt.update(1.01, -6.0, 1.0e-6)
    assert late.accepted is False and late.reason == 'out_of_order'
    assert filt.stamp == pytest.approx(1.02)
    assert (filt.z, filt.vertical_rate) == before[:2]
    assert filt.update(1.04, float('nan'), DEPTH_VARIANCE).reason == 'bad_measurement'
    assert filt.update(1.04, -8.0, 0.0).reason == 'bad_measurement'
    assert filt.update(1.04, -8.0, -1.0).reason == 'bad_measurement'
    assert filt.stamp == pytest.approx(1.02)


def test_a_measurement_gap_reinitializes_instead_of_inventing_a_rate():
    filt = DepthRateFilter(DENSITY, max_gap=0.20)
    filt.update(0.0, -8.0, DEPTH_VARIANCE)
    filt.update(0.02, -8.01, DEPTH_VARIANCE)
    jumped = filt.update(1.00, -7.50, DEPTH_VARIANCE)
    assert jumped.reason == 'reinitialized'
    assert jumped.z == pytest.approx(-7.50)
    assert jumped.vertical_rate == pytest.approx(0.0)
    bridged = DepthRateFilter(DENSITY, max_gap=0.20)
    bridged.update(0.0, -8.0, DEPTH_VARIANCE)
    kept = bridged.update(0.20, -8.02, DEPTH_VARIANCE)
    assert kept.reason == 'updated'
    assert kept.vertical_rate != 0.0


def test_stationary_rate_noise_is_below_the_raw_difference():
    rates = []
    raw = []
    for seed in (1, 2, 3):
        stamps, measurements = _stationary(20.0, seed)
        _filt, results = _run(zip(stamps, measurements))
        settled = [result.vertical_rate for result in results[int(2.0 / DT):]]
        rates.append(math.sqrt(sum(value * value for value in settled) / len(settled)))
        slope = np.diff(measurements) / DT
        raw.append(math.sqrt(float(np.mean(slope ** 2))))
    assert max(rates) < 0.05
    assert min(raw) > 0.5
    assert max(rates) < min(raw) / 10.0


def test_a_constant_descent_has_little_lag():
    filt = DepthRateFilter(DENSITY)
    velocity = -0.25
    for index in range(50):
        filt.update(index * DT, 0.0, DEPTH_VARIANCE)
    errors = []
    lags = []
    for index in range(1, 150):
        stamp = 1.0 + index * DT
        truth = velocity * index * DT
        result = filt.update(stamp, truth, DEPTH_VARIANCE)
        if stamp >= 2.0:
            errors.append(result.vertical_rate - velocity)
            lags.append(result.z - truth)
    assert abs(sum(errors) / len(errors)) < 0.02
    assert abs(sum(lags) / len(lags)) < 0.01


def test_a_depth_step_settles_without_a_long_delay():
    filt = DepthRateFilter(DENSITY)
    for index in range(50):
        filt.update(index * DT, 0.0, DEPTH_VARIANCE)
    target = -0.5
    reached = None
    for index in range(1, 200):
        stamp = 1.0 + index * DT
        result = filt.update(stamp, target, DEPTH_VARIANCE)
        if reached is None and result.z <= 0.9 * target:
            reached = stamp - 1.0
        if stamp >= 2.5:
            assert abs(result.z - target) < 0.02
            assert abs(result.vertical_rate) < 0.05
    assert reached is not None and reached < 0.40
    first = DepthRateFilter(DENSITY)
    first.update(0.0, 0.0, DEPTH_VARIANCE)
    moved = first.update(DT, target, DEPTH_VARIANCE)
    assert moved.vertical_rate < 0.0


def test_covariance_stays_symmetric_and_shrinks_with_a_tighter_measurement():
    loose, loose_results = _run(zip(*_stationary(8.0, 4)), variance=0.05)
    tight, tight_results = _run(zip(*_stationary(8.0, 4)), variance=DEPTH_VARIANCE)
    for result in loose_results + tight_results:
        if result.covariance is None:
            continue
        assert result.covariance[0][1] == pytest.approx(result.covariance[1][0])
        assert result.covariance[0][0] > 0.0
        assert result.covariance[1][1] > 0.0
        assert math.isfinite(result.covariance[0][0])
        assert math.isfinite(result.covariance[1][1])
    assert tight_results[-1].covariance[0][0] < loose_results[-1].covariance[0][0]
    assert loose.covariance[1][1] < 0.05
    assert tight.covariance[1][1] < loose.covariance[1][1]


def test_body_velocity_carries_only_the_filtered_vertical_rate():
    filt = DepthRateFilter(DENSITY)
    filt.update(0.0, -8.0, DEPTH_VARIANCE)
    result = filt.update(0.02, -8.004, DEPTH_VARIANCE)
    quaternion = rpy_to_quat(0.15, -0.25, 0.4)
    body = operational_body_velocity(quaternion, result.vertical_rate)
    roll, pitch, _yaw = quat_to_rpy(*quaternion)
    assert vertical_rate(roll, pitch, *body) == pytest.approx(result.vertical_rate)
    world = rotation_matrix(*quaternion) @ np.array(body)
    assert world[0] == pytest.approx(0.0, abs=1e-12)
    assert world[1] == pytest.approx(0.0, abs=1e-12)


def test_pairing_does_not_invent_a_timestamp():
    assert stamps_are_synchronized(10.0, 10.04, 0.05)
    assert not stamps_are_synchronized(10.0, 10.08, 0.05)
    assert not stamps_are_synchronized(10.0, float('nan'), 0.05)
    assert stamps_are_synchronized(10.0, 10.0, 0.05)
