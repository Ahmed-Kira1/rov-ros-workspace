"""Control-law signs, limits and the unsupported axes."""

import math

import numpy as np
import pytest

from rov_control.depth_heading import AxisGains, ControllerConfig, DepthHeadingController, State
from rov_control.geometry import rpy_to_quat


def level_state(z=-8.0, yaw=0.0, z_rate=0.0, yaw_rate=0.0):
    return State(z=z, roll=0.0, pitch=0.0, yaw=yaw, z_rate=z_rate, yaw_rate=yaw_rate)


def no_prefilter():
    cfg = ControllerConfig()
    cfg.depth.setpoint_rate = 0.0
    cfg.heading.setpoint_rate = 0.0
    return cfg


def test_reset_holds_current_state():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state(z=-8.0, yaw=0.7))
    w, diag = c.update(level_state(z=-8.0, yaw=0.7), 0.02)
    assert np.allclose(w, 0.0)
    assert diag['depth_target'] == pytest.approx(8.0)
    assert diag['heading_target'] == pytest.approx(0.7)


def test_shallower_setpoint_pushes_up():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state())
    c.set_depth_target(7.0)
    w, diag = c.update(level_state(), 0.02)
    assert w[2] > 0.0                    # body force.z up
    assert diag['depth_error'] == pytest.approx(-1.0)


def test_deeper_setpoint_pushes_down():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state())
    c.set_depth_target(8.5)
    w, _ = c.update(level_state(), 0.02)
    assert w[2] < 0.0


def test_left_turn_gives_positive_torque():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state())
    c.set_heading_target(math.radians(30))
    w, _ = c.update(level_state(), 0.02)
    assert w[5] > 0.0


def test_heading_wraps_short_way():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state(yaw=math.radians(170)))
    c.set_heading_target(math.radians(-170))
    w, diag = c.update(level_state(yaw=math.radians(170)), 0.02)
    assert diag['heading_error'] == pytest.approx(math.radians(20))
    assert w[5] > 0.0


def test_only_controllable_axes_are_commanded():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state())
    c.set_depth_target(3.0)
    c.set_heading_target(2.0)
    w, _ = c.update(State(-8.0, 0.1, -0.1, 0.0, 0.2, 0.3), 0.02)
    assert w[0] == 0.0 and w[1] == 0.0 and w[3] == 0.0 and w[4] == 0.0


def test_outputs_respect_limits():
    cfg = no_prefilter()
    c = DepthHeadingController(cfg)
    c.reset(level_state())
    c.set_depth_target(0.5)
    c.set_heading_target(math.pi - 0.01)
    w, diag = c.update(level_state(), 0.02)
    assert abs(w[2]) == pytest.approx(cfg.force_z_limit)
    assert abs(w[5]) <= cfg.torque_z_limit
    assert diag['depth_saturated'] == 1.0


def test_depth_setpoint_clamped_and_nan_rejected():
    c = DepthHeadingController()
    assert c.set_depth_target(50.0) == pytest.approx(9.0)
    assert c.set_depth_target(-1.0) == pytest.approx(0.5)
    with pytest.raises(ValueError):
        c.set_depth_target(math.nan)
    with pytest.raises(ValueError):
        c.set_heading_target(math.inf)


def test_derivative_opposes_vertical_motion():
    cfg = no_prefilter()
    cfg.depth = AxisGains(0.0, 0.0, 10.0, 1.0)
    c = DepthHeadingController(cfg)
    c.reset(level_state())
    w, _ = c.update(level_state(z_rate=0.2), 0.02)   # rising -> push down
    assert w[2] == pytest.approx(-2.0)


def test_feedforward_cancels_net_buoyancy():
    cfg = no_prefilter()
    cfg.net_buoyancy = 1.96
    c = DepthHeadingController(cfg)
    c.reset(level_state())
    w, _ = c.update(level_state(), 0.02)
    assert w[2] == pytest.approx(-1.96)


def test_tilt_compensation_applied():
    cfg = no_prefilter()
    cfg.depth = AxisGains(10.0, 0.0, 0.0, 1.0)
    c = DepthHeadingController(cfg)
    c.reset(level_state())
    c.set_depth_target(7.0)
    pitch = math.radians(20)
    w, diag = c.update(State(-8.0, 0.0, pitch, 0.0, 0.0, 0.0), 0.02)
    assert diag['force_z_world'] == pytest.approx(10.0)
    assert w[2] == pytest.approx(10.0 / math.cos(pitch))


def test_disabled_axis_outputs_zero():
    cfg = no_prefilter()
    cfg.depth.enabled = False
    c = DepthHeadingController(cfg)
    c.reset(level_state())
    c.set_depth_target(5.0)
    c.set_heading_target(0.5)
    w, _ = c.update(level_state(), 0.02)
    assert w[2] == 0.0 and w[5] > 0.0


def test_long_gap_skips_integration():
    c = DepthHeadingController(no_prefilter())
    c.reset(level_state())
    c.set_depth_target(7.0)
    c.update(level_state(), 5.0)
    assert c.depth_pid.integral == 0.0


def test_from_odometry_uses_body_twist():
    q = rpy_to_quat(0.0, 0.0, math.pi / 2)
    s = State.from_odometry((1.0, 2.0, -8.0), q, (0.0, 0.0, 0.1), (0.0, 0.0, 0.3))
    assert s.z == -8.0
    assert s.yaw == pytest.approx(math.pi / 2)
    assert s.z_rate == pytest.approx(0.1)
    assert s.yaw_rate == pytest.approx(0.3)


def test_non_finite_state_rejected():
    c = DepthHeadingController()
    c.reset(level_state())
    with pytest.raises(ValueError):
        c.update(level_state(z=math.nan), 0.02)
