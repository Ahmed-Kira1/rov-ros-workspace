"""Model-in-the-loop: default gains against 1-DOF heave and yaw models built from
simple_rov.yaml (quadratic drag included, Classic: no added mass). These values
are the predictions that the Gazebo tests are compared against."""

import math

import numpy as np
import pytest

from rov_control.depth_heading import ControllerConfig, DepthHeadingController
from rov_control.metrics import disturbance_metrics, hold_metrics, step_metrics
from rov_control.plant_model import PlantParams, simulate


@pytest.fixture(scope='module')
def plant(vehicle_params):
    return PlantParams.from_vehicle(vehicle_params)


def run(plant, cfg=None, duration=60.0, **kwargs):
    return simulate(DepthHeadingController(cfg or ControllerConfig()), plant, duration, **kwargs)


def test_plant_parameters(plant):
    assert plant.mass == pytest.approx(23.8)
    assert plant.izz == pytest.approx(0.497, abs=1e-3)


@pytest.mark.parametrize('target', [7.0, 9.0])
def test_depth_step_1m(plant, target):
    r = run(plant, setpoints=[(5.0, target, None)])
    m = step_metrics(r['t'], r['depth'], 5.0, 8.0, target, band_abs=0.05)
    assert m['overshoot_pct'] <= 10.0
    assert m['settling_time'] <= 15.0
    assert abs(m['steady_state_error']) <= 0.02


def test_heading_step_45(plant):
    r = run(plant, setpoints=[(5.0, None, math.radians(45))])
    m = step_metrics(r['t'], np.degrees(r['yaw']), 5.0, 0.0, 45.0, band_abs=2.0)
    assert m['overshoot_pct'] <= 10.0
    assert m['settling_time'] <= 10.0
    assert abs(m['steady_state_error']) <= 0.5


def test_heading_wrap_turns_20_degrees(plant):
    r = run(plant, yaw0=math.radians(170), setpoints=[(5.0, None, math.radians(-170))])
    final = math.degrees(r['yaw'][-1])
    assert final == pytest.approx(190.0, abs=0.5)     # turned +20 deg through 180
    assert np.max(np.degrees(r['yaw'])) < 195.0


def test_depth_disturbance_pulse(plant):
    r = run(plant, disturbance=lambda t: (-5.0 if 5.0 <= t < 8.0 else 0.0, 0.0))
    m = disturbance_metrics(r['t'], r['depth'], 8.0, 5.0, 8.0, band=0.05)
    assert m['max_deviation'] <= 0.3
    assert m['recovery_time'] <= 10.0


def test_constant_disturbance_removed_by_integral(plant):
    r = run(plant, duration=90.0, disturbance=lambda t: (3.0 if t >= 5.0 else 0.0, 0.0))
    m = hold_metrics(r['t'], r['depth'], 8.0, t_start=80.0)
    assert abs(m['mean_error']) <= 0.02


def test_heading_disturbance_pulse(plant):
    r = run(plant, disturbance=lambda t: (0.0, 0.3 if 5.0 <= t < 8.0 else 0.0))
    m = disturbance_metrics(r['t'], np.degrees(r['yaw']), 0.0, 5.0, 8.0, band=2.0)
    assert m['max_deviation'] <= 20.0
    assert m['recovery_time'] <= 10.0


def test_anti_windup_reduces_overshoot(plant):
    overshoot = {}
    for aw in (True, False):
        cfg = ControllerConfig(anti_windup=aw)
        cfg.depth.setpoint_rate = 0.0
        r = run(plant, cfg, duration=80.0, setpoints=[(5.0, 3.0, None)])
        overshoot[aw] = step_metrics(r['t'], r['depth'], 5.0, 8.0, 3.0, band_abs=0.05)['overshoot_pct']
    assert overshoot[True] < 10.0
    assert overshoot[False] > 2.0 * overshoot[True]


def test_large_step_with_prefilter_stays_unsaturated(plant):
    cfg = ControllerConfig()
    r = run(plant, cfg, duration=80.0, setpoints=[(5.0, 3.0, None)])
    assert np.max(np.abs(r['force_z'])) < cfg.force_z_limit
    m = step_metrics(r['t'], r['depth'], 5.0, 8.0, 3.0, band_abs=0.05)
    assert m['overshoot_pct'] <= 10.0
