"""PID terms, saturation and clamping anti-windup."""

import math

import pytest

from rov_control.pid import PID


def test_proportional_only():
    pid = PID(kp=2.0, ki=0.0, kd=0.0, output_limit=100.0, integral_limit=10.0)
    assert pid.update(1.5, 0.0, 0.05) == pytest.approx(3.0)
    assert not pid.saturated


def test_derivative_uses_given_rate():
    pid = PID(kp=0.0, ki=0.0, kd=4.0, output_limit=100.0, integral_limit=10.0)
    # measured rate +0.5 with constant reference: error_rate = -0.5
    assert pid.update(0.0, -0.5, 0.05) == pytest.approx(-2.0)


def test_integral_accumulates_and_is_bounded():
    pid = PID(kp=0.0, ki=1.0, kd=0.0, output_limit=100.0, integral_limit=0.3)
    for _ in range(10):
        pid.update(1.0, 0.0, 0.1)
    assert pid.integral == pytest.approx(0.3)


def test_output_saturation():
    pid = PID(kp=10.0, ki=0.0, kd=0.0, output_limit=5.0, integral_limit=1.0)
    assert pid.update(2.0, 0.0, 0.05) == pytest.approx(5.0)
    assert pid.saturated
    assert pid.update(-2.0, 0.0, 0.05) == pytest.approx(-5.0)


def test_anti_windup_stops_integration_when_saturated():
    pid = PID(kp=10.0, ki=1.0, kd=0.0, output_limit=5.0, integral_limit=100.0)
    for _ in range(100):
        pid.update(1.0, 0.0, 0.1)  # P alone already saturates
    assert pid.integral == pytest.approx(0.0)


def test_anti_windup_allows_unwinding():
    pid = PID(kp=10.0, ki=1.0, kd=0.0, output_limit=5.0, integral_limit=100.0)
    pid.reset(integral=20.0)
    pid.update(-1.0, 0.0, 0.1)  # saturated high, but the error pulls the output back
    assert pid.saturated
    assert pid.integral == pytest.approx(19.9)


def test_without_anti_windup_integral_winds_up():
    pid = PID(kp=10.0, ki=1.0, kd=0.0, output_limit=5.0, integral_limit=0.5, anti_windup=False)
    for _ in range(100):
        pid.update(1.0, 0.0, 0.1)
    assert pid.integral == pytest.approx(10.0)


def test_zero_dt_skips_integration():
    pid = PID(kp=1.0, ki=1.0, kd=0.0, output_limit=10.0, integral_limit=10.0)
    pid.update(1.0, 0.0, 0.0)
    assert pid.integral == 0.0


def test_non_finite_rejected():
    pid = PID(kp=1.0, ki=0.0, kd=0.0, output_limit=10.0, integral_limit=1.0)
    with pytest.raises(ValueError):
        pid.update(math.nan, 0.0, 0.05)
