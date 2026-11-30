"""Rate-limited setpoint prefilter."""

import math

import pytest

from rov_control.reference import RateLimitedSetpoint


def test_linear_ramp_reaches_target():
    ref = RateLimitedSetpoint(0.25)
    ref.reset(8.0)
    ref.set_target(7.0)
    ref.update(1.0)
    assert ref.value == pytest.approx(7.75)
    assert ref.rate == pytest.approx(-0.25)
    for _ in range(10):
        ref.update(1.0)
    assert ref.value == pytest.approx(7.0)
    assert ref.rate == 0.0


def test_zero_rate_disables_limit():
    ref = RateLimitedSetpoint(0.0)
    ref.reset(8.0)
    ref.set_target(2.0)
    assert ref.update(0.02) == pytest.approx(2.0)
    assert ref.rate == 0.0


def test_angular_turns_short_way():
    ref = RateLimitedSetpoint(0.1, angular=True)
    ref.reset(math.radians(170.0))
    ref.set_target(math.radians(-170.0))
    ref.update(1.0)
    assert ref.rate > 0.0
    for _ in range(10):
        ref.update(1.0)
    assert ref.value == pytest.approx(math.radians(-170.0))
