"""Metrics on analytic responses with known values."""

import math

import numpy as np
import pytest

from rov_control.metrics import disturbance_metrics, hold_metrics, step_metrics


def second_order(t, zeta, wn):
    wd = wn * math.sqrt(1 - zeta ** 2)
    phi = math.acos(zeta)
    return 1 - np.exp(-zeta * wn * t) * np.sin(wd * t + phi) / math.sqrt(1 - zeta ** 2)


def test_second_order_overshoot_and_settling():
    zeta, wn = 0.5, 1.0
    t = np.arange(0.0, 40.0, 0.001)
    y = second_order(t, zeta, wn)
    m = step_metrics(t, y, 0.0, 0.0, 1.0, band_abs=0.0, band_rel=0.02, sse_window=5.0)
    expected_os = 100 * math.exp(-zeta * math.pi / math.sqrt(1 - zeta ** 2))
    assert m['overshoot_pct'] == pytest.approx(expected_os, rel=1e-3)
    # the decay envelope exp(-zeta wn t)/sqrt(1-zeta^2) bounds the true settling time
    envelope = -math.log(0.02 * math.sqrt(1 - zeta ** 2)) / (zeta * wn)
    assert 5.0 < m['settling_time'] <= envelope
    assert abs(m['steady_state_error']) < 1e-3


def test_first_order_rise_time_and_negative_step():
    tau = 2.0
    t = np.arange(0.0, 30.0, 0.001)
    y = 8.0 - 1.0 * (1 - np.exp(-t / tau))   # 8 -> 7 (a step downwards)
    m = step_metrics(t, y, 0.0, 8.0, 7.0, band_abs=0.0)
    assert m['rise_time'] == pytest.approx(tau * math.log(9.0), rel=1e-3)
    assert m['overshoot_pct'] == 0.0
    assert m['settling_time'] == pytest.approx(tau * math.log(50.0), rel=1e-3)


def test_unsettled_response_gives_nan():
    t = np.linspace(0, 10, 101)
    y = 0.5 * t / 10
    m = step_metrics(t, y, 0.0, 0.0, 1.0, band_abs=0.01)
    assert math.isnan(m['settling_time'])


def test_hold_metrics():
    t = np.linspace(0, 1, 5)
    m = hold_metrics(t, np.array([1.0, 1.1, 0.9, 1.0, 1.0]), 1.0)
    assert m['max_abs_error'] == pytest.approx(0.1)
    assert m['rms_error'] == pytest.approx(math.sqrt(0.02 / 5))


def test_disturbance_recovery():
    t = np.arange(0.0, 20.0, 0.01)
    y = np.where((t > 5) & (t < 10), 0.2 * np.sin(np.pi * (t - 5) / 5), 0.0)
    m = disturbance_metrics(t, y, 0.0, 5.0, 8.0, band=0.05)
    assert m['max_deviation'] == pytest.approx(0.2, rel=1e-3)
    expected = 5 + 5 * (1 - math.asin(0.25) / math.pi) - 8.0
    assert m['recovery_time'] == pytest.approx(expected, abs=0.02)
