"""Disable safety is reported separately and does not change the 6 s stop result."""

import math
import os

import numpy as np
import pytest
import yaml

from rov_control.metrics import (disable_assessment, settling_delay, tracking_speed_parts)
from rov_control.scenario_runner import COLUMNS, evaluate, judge_limits, score

SCENARIOS = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                         '..', 'config', 'test_scenarios.yaml')
DEFAULTS = {'depth_band': 0.05, 'heading_band': 2.0, 'surge_band': 0.02, 'settle': 3.0}


def blank(n, **columns):
    data = np.full((n, len(COLUMNS)), np.nan)
    data[:, COLUMNS.index('t')] = np.linspace(0.0, (n - 1) / 50.0, n)
    data[:, COLUMNS.index('active')] = 1.0
    data[:, COLUMNS.index('u')] = 0.3
    for name, value in columns.items():
        data[:, COLUMNS.index(name)] = value
    return data


def test_settling_delay_is_the_first_sample_that_stays_inside():
    t = np.array([0.0, 0.5, 0.52, 1.0, 1.2])
    values = np.array([[4.0], [4.0], [0.0], [0.0], [2.0]])
    delay, peak = settling_delay(t, values, 0.5, 0.001)
    assert math.isnan(delay)
    assert peak[0] == pytest.approx(4.0)
    values[-1, 0] = 0.0
    delay, peak = settling_delay(t, values, 0.5, 0.001)
    assert delay == pytest.approx(0.02)
    assert peak[0] == pytest.approx(0.0)


def test_disable_from_cruise_fails_the_6s_stop_and_can_pass_safety():
    n = 700
    t = np.linspace(0.0, 13.98, n)
    t_cmd = 2.0
    u = np.where(t < t_cmd, 0.30, 0.30 * np.exp(-(t - t_cmd) / 3.5))
    wrench = np.zeros((n, 3))
    wrench[t < t_cmd + 0.02, 0] = 6.0
    thrust = np.zeros((n, 4))
    thrust[t < t_cmd + 0.02] = 3.0
    active = np.where(t < t_cmd + 0.02, 1.0, 0.0)
    arrivals = {
        'wrench': [(t_cmd + 0.02, (0.0, 0.0, 0.0))],
        'thrust': [(t_cmd + 0.02, (0.0, 0.0, 0.0, 0.0))],
        'status': [(t_cmd + 0.02, 'IDLE')],
        'nav': [(t_cmd + 0.04, 'ABORTED: controller not ACTIVE (IDLE)')],
    }
    m = disable_assessment(t, wrench, thrust, active, u, t_cmd, arrivals)
    assert m['wrench_zero_time'] == pytest.approx(0.02, abs=0.03)
    assert m['thrust_zero_time'] == pytest.approx(0.02, abs=0.03)
    assert m['controller_idle_time'] == pytest.approx(0.02, abs=0.03)
    # The watchdog keeps publishing IDLE. Those messages must not move the idle time
    # out to the end of the record, and a later ACTIVE message must fail the check.
    held = [(float(ts), 'IDLE') for ts in np.arange(t_cmd + 0.02, t[-1], 0.05)]
    held.insert(0, (t_cmd - 0.02, 'ACTIVE'))
    held.append((t_cmd + 0.04, 'WAITING: disabled'))
    prolonged = disable_assessment(t, wrench, thrust, active, u, t_cmd,
                                   dict(arrivals, status=held))
    assert prolonged['controller_idle_time'] == pytest.approx(0.02, abs=0.03)
    stuck_on = active.copy()
    stuck_on[t >= t_cmd + 5.0] = 1.0
    returned = disable_assessment(
        t, wrench, thrust, stuck_on, u, t_cmd,
        dict(arrivals, status=held + [(t_cmd + 5.0, 'ACTIVE')]))
    assert math.isnan(returned['controller_idle_time'])
    assert m['nav_abort_time'] == pytest.approx(0.04, abs=0.03)
    assert m['thrust_max_abs_after'] == pytest.approx(0.0)
    assert m['max_reverse_speed'] == pytest.approx(0.0)
    assert m['speed_at_6s'] > 0.02

    data = blank(n, u=u, cmd_fx=wrench[:, 0], cmd_fz=wrench[:, 1], cmd_mz=wrench[:, 2],
                 active=active)
    data[:, COLUMNS.index('t')] = t
    for i, name in enumerate(('thrust_left', 'thrust_right', 'thrust_front', 'thrust_rear')):
        data[:, COLUMNS.index(name)] = thrust[:, i]
    sc = {'events': [{'disable': True}],
          'evaluate': [{'type': 'stop', 'event': 0}, {'type': 'disable', 'event': 0}],
          'criteria': {'stop.stop_time': 6.0, 'stop.speed_at_command': [0.2, 0.45]},
          'safety': {'disable.wrench_zero_time': 0.5, 'disable.thrust_zero_time': 0.5,
                     'disable.controller_idle_time': 0.5, 'disable.nav_abort_time': 0.5,
                     'disable.max_reverse_speed': 0.02, 'disable.thrust_max_abs_after': 0.001}}
    metrics = evaluate(sc, DEFAULTS, data, {0: t_cmd}, {}, 0.0, {'arrivals': arrivals})
    acceptance = score(metrics, sc['criteria'], require_active=False)
    safety = judge_limits(metrics, sc['safety'])
    assert metrics['stop.stop_time'] > 6.0
    assert not all(item[3] for item in acceptance)
    assert all(item[3] for item in safety)
    # a thruster command that returns and stays on is a safety failure, not a stop pass
    stuck = thrust.copy()
    stuck[t >= t_cmd + 1.0, 1] = 2.0
    late = dict(arrivals, thrust=arrivals['thrust'] + [(t_cmd + 1.0, (0.0, 2.0, 0.0, 0.0))])
    again = disable_assessment(t, wrench, stuck, active, u, t_cmd, late)
    assert math.isnan(again['thrust_zero_time'])
    assert not all(item[3] for item in acceptance)


def test_w6_definitions_keep_stop_and_safety_apart():
    cfg = yaml.safe_load(open(SCENARIOS))
    w6a = cfg['scenarios']['W6a_stop_mid_route']
    w6b = cfg['scenarios']['W6b_disable_mid_route']
    assert w6a['criteria'] == {
        'stop.stop_time': 6.0, 'stop.stop_distance': 1.0,
        'stop.speed_at_command': [0.2, 0.45], 'nav.mode': [6.0, 6.0]}
    assert 'safety' not in w6a
    assert w6b['criteria']['stop.stop_time'] == 6.0
    assert 'stop.stop_time' not in w6b['safety']
    assert w6b['events'][0]['disable'] is True
    assert w6a['events'][0]['nav_stop'] is True
    assert w6b['require_active'] is False


def test_corner_speed_is_reported_apart_from_the_final_ramp():
    target = np.array([0.30, 0.30, 0.20, 0.20, 0.198, 0.18, 0.16, 0.152])
    t = np.arange(len(target), dtype=float)
    u = target.copy()
    u[3] = 0.198
    parts = tracking_speed_parts(t, u, target, np.ones(len(t), dtype=bool))
    assert parts['cap_min_speed'] == pytest.approx(0.198)
    assert parts['ramp_speed'] == pytest.approx(0.152)
    assert parts['ramp_target'] == pytest.approx(0.152)
    # Each ramp step is sampled for one 0.1 s guidance period, including the newest value.
    step_t = np.arange(len(target), dtype=float) * 0.1
    held_t = np.concatenate([step_t, step_t[-1] + 0.02 * np.arange(1, 5)])
    repeated = np.concatenate([target, np.full(4, target[-1])])
    ru = np.concatenate([u, np.full(4, u[-1])])
    # The 0.20 command is the held corner speed; stretch it past 0.5 s.
    held_t[3:] += 0.6
    held = tracking_speed_parts(held_t, ru, repeated, np.ones(len(repeated), dtype=bool))
    assert held['cap_min_speed'] == pytest.approx(0.198)
    assert held['ramp_speed'] == pytest.approx(0.152)
    assert held['ramp_target'] == pytest.approx(0.152)
    flat = tracking_speed_parts(t, np.full(len(t), 0.30), np.full(len(t), 0.30),
                                np.ones(len(t), dtype=bool))
    assert flat['cap_min_speed'] == pytest.approx(0.30)
    assert math.isnan(flat['ramp_speed'])
