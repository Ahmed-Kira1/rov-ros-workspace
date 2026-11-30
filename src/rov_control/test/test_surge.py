"""Surge-speed loop: control law, limits, and model-in-the-loop predictions.

The model-in-the-loop numbers are the predictions the Gazebo S-scenarios are
compared against (planar model from simple_rov.yaml, Classic: no added mass)."""

import math

import numpy as np
import pytest

from rov_control.depth_heading import ControllerConfig, DepthHeadingController, State
from rov_control.metrics import disturbance_metrics, hold_metrics, step_metrics, stop_metrics
from rov_control.plant_model import PlantParams, simulate_planar


def surge_config(**kw):
    cfg = ControllerConfig()
    cfg.surge.enabled = True
    for k, v in kw.items():
        setattr(cfg.surge, k, v)
    return cfg


def state(u=0.0, z=-8.0, yaw=0.0):
    return State(z, 0.0, 0.0, yaw, 0.0, 0.0, u)


def test_disabled_by_default_gives_zero_force_x():
    c = DepthHeadingController()
    c.reset(state(0.4))
    c.set_surge_target(0.3)
    for _ in range(50):
        w, diag = c.update(state(0.4), 0.02)
        assert w[0] == 0.0
    assert diag['force_x'] == 0.0


def test_six_positional_state_fields_still_work():
    s = State(-8.0, 0.0, 0.0, 0.0, 0.0, 0.0)
    assert s.surge_speed == 0.0 and s.is_finite()


def test_feedforward_at_steady_speed():
    c = DepthHeadingController(surge_config(accel_limit=0.0))
    c.reset(state(0.3))
    c.set_surge_target(0.3)
    w, diag = c.update(state(0.3), 0.02)
    assert w[0] == pytest.approx(5.0 * 0.3 + 31.5 * 0.09)
    assert diag['surge_error'] == 0.0


def test_setpoint_clamping_and_nan():
    c = DepthHeadingController(surge_config())
    assert c.set_surge_target(1.0) == 0.5
    assert c.set_surge_target(-1.0) == -0.1
    with pytest.raises(ValueError):
        c.set_surge_target(float('nan'))


def test_bumpless_start_ramps_from_measured_speed_to_zero():
    c = DepthHeadingController(surge_config())
    c.reset(state(0.4))
    _, diag = c.update(state(0.4), 0.02)
    assert diag['surge_ref'] == pytest.approx(0.4 - 0.1 * 0.02)
    assert diag['surge_target'] == 0.0


def test_force_x_saturates():
    c = DepthHeadingController(surge_config(accel_limit=0.0))
    c.reset(state(0.0))
    c.set_surge_target(0.5)
    w, diag = c.update(state(-0.5), 0.02)
    assert w[0] == pytest.approx(20.0)
    assert diag['surge_saturated'] == 1.0


def test_configure_rejects_negative_limits():
    c = DepthHeadingController()
    cfg = surge_config(max_speed=-0.1)
    with pytest.raises(ValueError):
        c.configure(cfg)


# ------------------------------------------------------------ model-in-the-loop
@pytest.fixture(scope='module')
def plant(vehicle_params):
    return PlantParams.from_vehicle(vehicle_params)


def run(plant, cfg=None, duration=40.0, **kw):
    return simulate_planar(DepthHeadingController(cfg or surge_config()), plant, duration,
                           physics_dt=0.002, **kw)


def test_plant_surge_parameters(plant):
    assert plant.surge_mass == pytest.approx(23.8)
    assert (plant.surge_lin, plant.surge_quad) == (-5.0, -31.5)


def test_speed_step_prefiltered(plant):
    r = run(plant, setpoints=[(5.0, None, None, 0.3)])
    m = step_metrics(r['t'], r['u'], 5.0, 0.0, 0.3, band_abs=0.02, band_rel=0.05)
    assert m['overshoot_pct'] <= 2.0
    assert m['settling_time'] <= 4.0
    assert abs(m['steady_state_error']) <= 0.002
    assert np.max(np.abs(r['depth'] - 8.0)) < 1e-6
    assert np.max(np.abs(r['yaw'])) < 1e-6


@pytest.mark.parametrize('scale', [0.5, 1.5])
def test_speed_step_with_wrong_feedforward(plant, scale):
    cfg = surge_config()
    for k in ('mass', 'drag_linear', 'drag_quadratic'):
        setattr(cfg.surge, k, getattr(cfg.surge, k) * scale)
    r = run(plant, cfg, setpoints=[(5.0, None, None, 0.3)])
    m = step_metrics(r['t'], r['u'], 5.0, 0.0, 0.3, band_abs=0.02, band_rel=0.05)
    assert m['overshoot_pct'] <= 20.0
    assert m['settling_time'] <= 6.0
    assert abs(m['steady_state_error']) <= 0.005


def test_stop_from_cruise(plant):
    r = run(plant, setpoints=[(0.0, None, None, 0.3), (20.0, None, None, 0.0)])
    m = stop_metrics(r['t'], r['x'], r['y'], r['u'], 20.0)
    assert m['stop_time'] <= 4.0
    assert m['stop_distance'] <= 0.6
    assert m['max_reverse_speed'] <= 0.01


def test_constant_drag_disturbance(plant):
    r = run(plant, duration=50.0, setpoints=[(0.0, None, None, 0.3)],
            disturbance=lambda t: (-3.0 if t >= 20.0 else 0.0, 0.0, 0.0))
    m = disturbance_metrics(r['t'], r['u'], 0.3, 20.0, 50.0, band=0.02)
    assert 0.03 <= m['max_deviation'] <= 0.08
    assert abs(hold_metrics(r['t'], r['u'], 0.3, t_start=40.0)['mean_error']) <= 0.002


def test_speed_request_clamped(plant):
    r = run(plant, setpoints=[(0.0, None, None, 1.0)])
    assert r['surge_target'][-1] == pytest.approx(0.5)
    assert r['u'][-1] == pytest.approx(0.5, abs=0.005)
    assert np.max(np.abs(r['force_x'])) <= 20.0


def test_turn_at_speed_keeps_depth_and_speed(plant):
    r = run(plant, duration=60.0, setpoints=[(0.0, None, None, 0.3),
                                             (20.0, None, math.radians(90), None)])
    after = r['t'] > 20.0
    assert np.max(np.abs(r['depth'] - 8.0)) < 0.01
    assert np.min(r['u'][after]) > 0.29
    assert math.degrees(r['yaw'][-1]) == pytest.approx(90.0, abs=1.0)
