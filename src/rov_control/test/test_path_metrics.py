"""Path-following metrics on constructed trajectories."""

import math

import numpy as np
import pytest

from rov_control.metrics import (endpoint_metrics, path_metrics, polyline_errors,
                                 speed_metrics, stop_metrics)

L_PATH = np.array([[0.0, 0.0, -8.0], [10.0, 0.0, -8.0], [10.0, 10.0, -9.0]])


def test_polyline_errors_sign_and_along():
    cross, along, vert, seg = polyline_errors([5, 5, 11, 10.5], [1, -2, 5, -0.5],
                                              [-7.9, -8, -8.5, -8], L_PATH)
    np.testing.assert_allclose(cross, [1.0, -2.0, -1.0, -0.70710678], atol=1e-6)
    np.testing.assert_allclose(along[:3], [5.0, 5.0, 15.0])
    np.testing.assert_allclose(vert[:3], [0.1, 0.0, 0.0], atol=1e-12)
    assert list(seg[:3]) == [0, 0, 1]


def test_path_metrics_convergence_and_crossover():
    t = np.arange(0.0, 30.0, 0.1)
    e = 2.0 * np.exp(-t / 3.0) * np.cos(0.5 * t)   # decaying, overshoots to the right
    m = path_metrics(t, t * 0.3, e, np.full_like(t, -8.0), L_PATH, band=0.2)
    assert m['cross_track_max'] == pytest.approx(2.0, abs=1e-6)
    assert m['crossover'] == pytest.approx(-np.min(e), abs=1e-6)
    inside = np.abs(e) < 0.2
    last_out = np.nonzero(~inside)[0][-1]
    assert m['convergence_time'] == pytest.approx(t[last_out + 1])


def test_speed_metrics():
    m = speed_metrics([0.3, 0.31, 0.29, 0.5], [0.3] * 4, mask=[1, 1, 1, 0])
    assert m['speed_error_max'] == pytest.approx(0.01)
    assert m['speed_error_mean'] == pytest.approx(0.0, abs=1e-12)


def test_stop_metrics_first_order_decay():
    t = np.arange(0.0, 20.0, 0.01)
    u = np.where(t < 5, 0.3, 0.3 * np.exp(-(t - 5) / 2.0))
    x = np.concatenate(([0.0], np.cumsum(0.5 * (u[1:] + u[:-1]) * np.diff(t))))
    m = stop_metrics(t, x, np.zeros_like(t), u, 5.0)
    assert m['stop_time'] == pytest.approx(2.0 * math.log(0.3 / 0.02), abs=0.02)
    assert m['stop_distance'] == pytest.approx(0.6 * (1 - 0.02 / 0.3), abs=0.01)
    assert m['max_reverse_speed'] == 0.0


def test_endpoint_metrics():
    t = np.arange(0.0, 20.0, 0.1)
    x = np.full_like(t, 10.0)
    y = np.minimum(t, 10.2)          # passes the end (10, 10) by 0.2 m and stays
    m = endpoint_metrics(t, x, y, np.full_like(t, -9.0), np.zeros_like(t), L_PATH, t_done=12.0)
    assert m['end_error'] == pytest.approx(0.2)
    assert m['overshoot_past_end'] == pytest.approx(0.2)
    assert m['drift_after_done'] == pytest.approx(0.0)
