"""DONE is timed from odometry stamps, then scored on the first sample after it."""

import math

import numpy as np
import pytest

from rov_control.metrics import (DONE_SAMPLE_TOLERANCE, done_transition_stamp,
                                 endpoint_metrics, first_sample_at_or_after)
from rov_control.scenario_runner import score

PATH = np.array([[0.0, 0.0, -8.0], [10.0, 0.0, -8.0]])
# The braking sample the 0.1 s /clock bucket selected in the W1 log, still BRAKE.
W1_T = np.array([121.215, 121.235, 121.255, 121.275, 121.295])
W1_U = np.array([0.020624, 0.018386, 0.016154, 0.013927, 0.011706])


def _endpoint(t, u, t_done, drift_window=10.0):
    z = np.zeros_like(t, dtype=float)
    return endpoint_metrics(t, z, z, z, u, PATH, t_done, drift_window=drift_window)


def _scored(speed, limit=0.02):
    metrics = {'end.speed_after_done': speed, 'allocator_mismatch': 0.0,
               'inactive_fraction': 0.0}
    return score(metrics, {'end.speed_after_done': limit})[0]


def test_done_uses_the_newest_odometry_stamp_not_a_later_one():
    events = [
        ('odom', 0.00),
        ('odom', 0.02),
        ('status', 'BRAKE'),
        ('status', 'DONE: stopped 0.14 m from the end point'),
        ('odom', 0.04),
        ('status', 'DONE'),
    ]
    assert done_transition_stamp(events) == pytest.approx(0.02)


def test_out_of_order_odometry_does_not_move_the_transition():
    events = [
        ('odom', 121.235),
        ('odom', 121.255),
        ('odom', 121.275),
        ('odom', 121.215),  # arrived late, still BRAKE in the W1 log
        ('status', 'DONE'),
        ('odom', 121.195),
        ('status', 'DONE'),
        ('odom', 121.295),
    ]
    assert done_transition_stamp(events) == pytest.approx(121.275)
    t = np.array([121.295, 121.215, 121.275, 121.255])
    u = np.array([0.011706, 0.020624, 0.013927, 0.016154])
    assert first_sample_at_or_after(t, 121.275) == 2
    speed = _endpoint(t, u, done_transition_stamp(events))['speed_after_done']
    # 0.011706 is later in the window; 0.020624 arrived late but is before DONE.
    assert speed == pytest.approx(0.013927)
    assert np.min(np.abs(u[t >= 121.275])) == pytest.approx(0.011706)


def test_status_before_any_odometry_is_not_a_stamp():
    assert math.isnan(done_transition_stamp([('status', 'DONE')]))
    assert done_transition_stamp([('odom', 1.0), ('status', 'BRAKE')]) is None
    assert math.isnan(_endpoint(np.array([0.0, 1.0]), np.array([0.3, 0.0]), math.nan)
                      ['speed_after_done'])


def test_missing_sample_is_not_replaced_by_a_later_slower_one():
    t = np.array([0.00, 0.20, 1.00])
    u = np.array([0.30, 0.001, 0.0])
    m = _endpoint(t, u, 0.05)
    assert math.isnan(m['speed_after_done'])
    assert math.isnan(m['end_error'])
    t = np.array([0.02, 0.20])
    u = np.array([np.nan, 0.001])
    assert math.isnan(_endpoint(t, u, 0.02)['speed_after_done'])


def test_invalid_sample_inside_the_tolerance_uses_the_next_one_only():
    t = np.array([0.02, 0.04, 0.20])
    u = np.array([np.nan, 0.018, 0.001])
    assert _endpoint(t, u, 0.02)['speed_after_done'] == pytest.approx(0.018)
    assert DONE_SAMPLE_TOLERANCE == pytest.approx(0.05)
    assert _endpoint(np.array([1.05, 2.0]), np.array([0.02, 0.0]), 1.0)['speed_after_done'] == \
        pytest.approx(0.02)
    assert math.isnan(_endpoint(np.array([1.0501, 2.0]), np.array([0.02, 0.0]), 1.0)
                      ['speed_after_done'])


def test_speed_limit_boundary_uses_the_window_maximum():
    assert _endpoint(np.array([0.0, 0.02, 0.04]), np.array([0.02, 0.01, 0.005]), 0.0)[
        'speed_after_done'] == pytest.approx(0.02)
    assert _scored(0.02)[3]
    above = _endpoint(np.array([0.0, 0.02, 5.0]), np.array([0.01, 0.005, 0.0200001]), 0.0)
    assert above['speed_after_done'] == pytest.approx(0.0200001)
    assert not _scored(above['speed_after_done'])[3]
    assert not _scored(0.020624)[3]
    held = _endpoint(np.array([0.0, 1.0, 10.0, 10.02]), np.array([0.005, 0.019, 0.02, 0.5]), 0.0)
    assert held['speed_after_done'] == pytest.approx(0.02)


def test_w1_clock_bucket_is_not_the_done_stamp():
    events = [('odom', s) for s in W1_T[:-1]] + [('status', 'DONE'), ('odom', W1_T[-1])]
    stamp = done_transition_stamp(events)
    assert stamp == pytest.approx(121.275)
    m = _endpoint(W1_T, W1_U, stamp)
    assert m['speed_after_done'] == pytest.approx(0.013927)
    assert _scored(m['speed_after_done'])[3]
    clock = _endpoint(W1_T, W1_U, 121.2)
    assert clock['speed_after_done'] == pytest.approx(0.020624)
    assert not _scored(clock['speed_after_done'])[3]
