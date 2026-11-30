"""Scenario scoring without Gazebo: YAML loads, and evaluate() names its metrics."""

import math
import os

import numpy as np
import pytest
import yaml

from rov_control.guidance import MODE_CODES
from rov_control.scenario_runner import COLUMNS, evaluate, score

SCENARIOS = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         '..', 'config', 'test_scenarios.yaml')
DEFAULTS = {'depth_band': 0.05, 'heading_band': 2.0, 'surge_band': 0.02, 'settle': 3.0}


def blank(n, **columns):
    data = np.full((n, len(COLUMNS)), np.nan)
    data[:, COLUMNS.index('t')] = np.linspace(0.0, n / 50.0, n)
    data[:, COLUMNS.index('active')] = 1.0
    data[:, COLUMNS.index('yaw')] = 0.0
    data[:, COLUMNS.index('depth')] = 8.0
    data[:, COLUMNS.index('depth_ref')] = 8.0
    data[:, COLUMNS.index('u')] = 0.0
    data[:, COLUMNS.index('depth_saturated')] = 0.0
    data[:, COLUMNS.index('heading_saturated')] = 0.0
    for name, value in columns.items():
        data[:, COLUMNS.index(name)] = value
    return data


def test_scenario_file_lists_surge_and_route_cases():
    cfg = yaml.safe_load(open(SCENARIOS))
    names = set(cfg['scenarios'])
    for name in ('S1_surge_step_0p3', 'S3_surge_stop', 'S4_surge_setpoint_silence',
                 'S7_turn_at_0p3', 'R1_T2a_surge_off', 'R2_T1_surge_idle',
                 'W1_classic_pipeline', 'W3_l_turn_stop', 'W5_slope',
                 'W6a_stop_mid_route', 'W6b_disable_mid_route'):
        assert name in names
    for name, sc in cfg['scenarios'].items():
        assert 'duration' in sc, name
        assert 'evaluate' in sc, name
    assert cfg['scenarios']['W6b_disable_mid_route']['require_active'] is False


def test_depth_step_metric_names_are_unchanged():
    n = 200
    depth = np.where(np.linspace(0, 4, n) < 1.0, 8.0, 7.0)
    data = blank(n, depth=depth)
    fired = {0: 0.5}
    sc = {'events': [{'depth': 7.0}], 'evaluate': [{'axis': 'depth', 'type': 'step', 'event': 0}]}
    m = evaluate(sc, DEFAULTS, data, fired, {}, 0.0)
    assert 'depth.overshoot_pct' in m and math.isfinite(m['depth.overshoot_pct'])
    assert 'depth.steady_state_error' in m
    scored = score(m, {'depth.overshoot_pct': 1.0})
    assert any(item[0] == 'depth.overshoot_pct' and item[3] for item in scored)


def test_stop_and_inactive_waiver():
    n = 400
    t = np.linspace(0, 8, n)
    u = np.where(t < 2.0, 0.3, 0.3 * np.exp(-(t - 2.0)))
    data = blank(n, u=u, x=np.cumsum(np.r_[0, np.diff(t) * u[1:]]))
    data[:, COLUMNS.index('t')] = t
    m = evaluate({'events': [{}, {}], 'evaluate': [{'type': 'stop', 'event': 1}]},
                 DEFAULTS, data, {1: 2.0}, {}, 0.0)
    assert m['stop.speed_at_command'] == pytest.approx(0.3, abs=0.02)
    assert m['stop.stop_time'] < 6.0
    m['inactive_fraction'] = 0.4
    active = score(m, {}, require_active=True)
    waived = score(m, {}, require_active=False)
    assert any(item[0] == 'inactive_fraction' and not item[3] for item in active)
    assert all(item[0] != 'inactive_fraction' for item in waived)


def test_path_metrics_on_a_straight_track():
    n = 500
    x = np.linspace(0.0, 10.0, n)
    data = blank(n, x=x, y=np.zeros(n), z=np.full(n, -8.48), u=np.full(n, 0.3),
                 surge_target=np.full(n, 0.3), segment=np.zeros(n),
                 nav_mode=np.full(n, MODE_CODES['TRACK']))
    path = np.array([[0.0, 0.0, -8.48], [10.0, 0.0, -8.48]])
    sc = {'evaluate': [{'type': 'path', 'cruise': 0.3}, {'type': 'endpoint', 'name': 'end'},
                       {'type': 'nav_status', 'name': 'nav'}]}
    m = evaluate(sc, DEFAULTS, data, {}, {}, 0.0, {'path': path, 't_done': 10.0,
                                                   'nav_status': 'DONE'})
    assert m['path.cross_track_max'] == pytest.approx(0.0, abs=1e-6)
    assert m['path.time_ratio'] == pytest.approx(0.3, abs=0.05)
    assert m['end.end_error'] < 0.3
    assert m['nav.mode'] == MODE_CODES['DONE']
    assert not math.isnan(m['path.vertical_rms'])
