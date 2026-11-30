"""Segment windows, fresh references, steady tracking, and the cruise trigger."""

import math

import numpy as np
import pytest

from rov_control.guidance import MODE_CODES
from rov_control.metrics import (CruiseTrigger, coast_metrics, reference_at,
                                 steady_tracking_mask, step_metrics, sustained_cruise_index)
from rov_control.scenario_runner import COLUMNS, evaluate, references_match, score

ALIGN, TRACK, TURN = MODE_CODES['ALIGN'], MODE_CODES['TRACK'], MODE_CODES['TURN']
DEFAULTS = {'depth_band': 0.05, 'heading_band': 2.0, 'surge_band': 0.02, 'settle': 3.0}


def blank(n, **columns):
    data = np.full((n, len(COLUMNS)), np.nan)
    data[:, COLUMNS.index('t')] = np.linspace(0.0, (n - 1) / 50.0, n)
    data[:, COLUMNS.index('active')] = 1.0
    data[:, COLUMNS.index('u')] = 0.0
    data[:, COLUMNS.index('depth')] = 8.0
    data[:, COLUMNS.index('depth_ref')] = 8.0
    for name, value in columns.items():
        data[:, COLUMNS.index(name)] = value
    return data


def test_each_speed_segment_has_its_own_window():
    t = np.arange(0.0, 55.0, 0.02)
    u = np.full_like(t, 0.3)
    rise = (t >= 20.0) & (t < 23.0)
    hold = (t >= 23.0) & (t < 35.0)
    fall = (t >= 35.0) & (t < 38.0)
    u[rise] = 0.3 + 0.2 * (t[rise] - 20.0) / 3.0
    u[hold] = 0.5
    u[fall] = 0.5 - 0.2 * (t[fall] - 35.0) / 3.0
    whole = step_metrics(t, u, 20.0, 0.3, 0.5, band_abs=0.02, band_rel=0.05)
    segment = step_metrics(t, u, 20.0, 0.3, 0.5, band_abs=0.02, band_rel=0.05, t_end=35.0)
    assert whole['steady_state_error'] == pytest.approx(0.2, abs=1e-6)
    assert math.isnan(whole['settling_time'])
    assert segment['steady_state_error'] == pytest.approx(0.0, abs=1e-6)
    assert 2.0 < segment['settling_time'] < 8.0
    # the sample exactly at the next command is not part of this segment
    cut = step_metrics(np.array([0.0, 9.9, 10.0]), np.array([1.0, 1.0, 0.0]),
                       0.0, 0.0, 1.0, band_abs=0.02, t_end=10.0)
    assert cut['steady_state_error'] == pytest.approx(0.0)

    data = blank(len(t), u=u)
    data[:, COLUMNS.index('t')] = t
    sc = {'events': [{'surge': 0.3, 'at': 5.0}, {'surge': 0.5, 'at': 20.0},
                     {'surge': 0.3, 'at': 35.0}],
          'evaluate': [{'axis': 'surge', 'type': 'step', 'event': 1, 'name': 'surge_up',
                        'band_abs': 0.02, 'band_rel': 0.05},
                       {'axis': 'surge', 'type': 'step', 'event': 2, 'name': 'surge_down',
                        'band_abs': 0.02, 'band_rel': 0.05}]}
    m = evaluate(sc, DEFAULTS, data, {1: 20.0, 2: 35.0}, {}, 0.0)
    assert m['surge_up.steady_state_error'] == pytest.approx(0.0, abs=1e-6)
    assert m['surge_up.settling_time'] < 8.0
    assert abs(m['surge_down.steady_state_error']) < 0.01
    judged = score(m, {'surge_up.steady_state_error': 0.01, 'surge_up.settling_time': 8.0,
                       'surge_down.steady_state_error': 0.01, 'surge_down.settling_time': 8.0})
    assert all(item[3] for item in judged)


def test_hold_ignores_a_stale_reference_before_the_window():
    assert not references_match(9.0, 0.0, 0.0, 8.0, 0.0, 0.0, 0.05, math.radians(2.0))
    assert references_match(8.04, 0.0, 0.0, 8.0, 0.0, 0.0, 0.05, math.radians(2.0))
    assert not references_match(8.06, 0.0, 0.0, 8.0, 0.0, 0.0, 0.05, math.radians(2.0))
    assert references_match(8.0, -math.pi, 0.0, 8.0, math.pi, 0.0, 0.05, 0.05)
    assert not references_match(8.0, 0.0, 0.3, 8.0, 0.0, 0.0, 0.05, 0.05)
    assert not references_match(math.nan, 0.0, 0.0, 8.0, 0.0, 0.0, 0.05, 0.05)

    n = 300
    ref = np.full(n, 8.0)
    ref[0] = 9.0
    data = blank(n, depth=np.full(n, 8.0), depth_ref=ref)
    m = evaluate({'evaluate': [{'axis': 'depth', 'type': 'hold', 'from': 5.0}]},
                 DEFAULTS, data, {}, {}, 0.0)
    assert m['depth.max_abs_error'] == pytest.approx(0.0)
    assert reference_at(data[:, 0], ref, 5.0) == pytest.approx(8.0)
    # a reference that is still wrong during the hold is a real miss
    data = blank(n, depth=np.full(n, 8.0), depth_ref=np.full(n, 9.0))
    m = evaluate({'evaluate': [{'axis': 'depth', 'type': 'hold', 'from': 5.0}]},
                 DEFAULTS, data, {}, {}, 0.0)
    assert m['depth.max_abs_error'] == pytest.approx(1.0)
    assert not score(m, {'depth.max_abs_error': 0.05})[0][3]


def test_steady_tracking_keeps_slowdowns_and_drops_only_the_post_turn_ramp():
    t = np.arange(0.0, 8.0, 0.02)
    mode = np.full(t.shape, TRACK)
    mode[t < 1.0] = TURN
    u = np.clip((t - 1.0) * 0.3, 0.0, 0.3)
    u[t >= 4.0] = np.maximum(0.30 - 0.18 * (t[t >= 4.0] - 4.0), 0.12)
    target = np.where(t < 3.0, 0.30, 0.20)
    target[t < 1.0] = 0.0
    seg = np.zeros_like(t)
    mask = steady_tracking_mask(t, mode, seg, u, target, above=0.15, band=0.02)
    assert not mask[np.argmin(np.abs(t - 1.02))]
    assert u[mask].min() == pytest.approx(0.12, abs=1e-6)
    assert u[mask].min() < 0.20
    # never entering the band does not hide the low speed
    slow = np.full_like(t, 0.05)
    slow_mask = steady_tracking_mask(t, mode, seg, slow, np.full_like(t, 0.3), above=0.15)
    assert slow_mask.any() and slow[slow_mask].min() == pytest.approx(0.05)
    # exactly the band edge is the first kept sample, and arrival order does not matter
    edge_t = np.array([0.3, 0.0, 0.1, 0.2])
    edge_u = np.array([0.30, 0.0, 0.279, 0.28])
    edge_mode = np.array([TRACK, TURN, TRACK, TRACK])
    edge = steady_tracking_mask(edge_t, edge_mode, np.zeros(4), edge_u, np.full(4, 0.30),
                                above=0.15, band=0.02)
    assert list(np.round(edge_u[edge], 5)) == [0.3, 0.28]
    kept = float(np.min(edge_u[edge]))
    assert score({'corner.min_speed': kept, 'allocator_mismatch': 0.0, 'inactive_fraction': 0.0},
                 {'corner.min_speed': [0.15, 0.45]})[0][3]
    assert not score({'corner.min_speed': 0.149, 'allocator_mismatch': 0.0, 'inactive_fraction': 0.0},
                     {'corner.min_speed': [0.15, 0.45]})[0][3]


def test_cruise_trigger_needs_a_sustained_inspection_interval():
    t = np.arange(0.0, 3.0, 0.02)
    u = np.full_like(t, 0.30)
    mode = np.full_like(t, TRACK)
    seg = np.zeros_like(t)
    idx = sustained_cruise_index(t, u, mode, seg, 0.2, 0.45, 1.0)
    assert t[idx] == pytest.approx(1.0, abs=0.02)
    assert sustained_cruise_index(t[t < 0.9], u[t < 0.9], mode[t < 0.9], seg[t < 0.9],
                                  0.2, 0.45, 1.0) is None
    approach = seg.copy()
    approach[:] = -1
    assert sustained_cruise_index(t, u, mode, approach, 0.2, 0.45, 1.0) is None
    # bounds are inclusive; a value outside either end never completes the interval
    assert sustained_cruise_index(t, np.full_like(t, 0.20), mode, seg, 0.2, 0.45, 1.0) is not None
    assert sustained_cruise_index(t, np.full_like(t, 0.45), mode, seg, 0.2, 0.45, 1.0) is not None
    assert sustained_cruise_index(t, np.full_like(t, 0.199), mode, seg, 0.2, 0.45, 1.0) is None
    assert sustained_cruise_index(t, np.full_like(t, 0.451), mode, seg, 0.2, 0.45, 1.0) is None
    broken = mode.copy()
    broken[(t >= 0.5) & (t < 0.7)] = TURN
    idx = sustained_cruise_index(t, u, broken, seg, 0.2, 0.45, 1.0)
    assert t[idx] == pytest.approx(1.7, abs=0.03)
    # stamps, not arrival order: the completing sample is t=0.16, which is stored last
    stamps = np.array([0.20, 0.00, 0.04, 0.08, 0.12, 0.16])
    idx = sustained_cruise_index(stamps, np.full(6, 0.30), np.full(6, TRACK), np.zeros(6),
                                 0.2, 0.45, 0.16, max_gap=0.05)
    assert idx == 5 and stamps[idx] == pytest.approx(0.16)
    # a hole longer than the gap restarts the interval, so an early fast sample is not enough
    gapped = np.array([0.00, 0.02, 0.04, 0.50, 0.52])
    assert sustained_cruise_index(gapped, np.full(5, 0.30), np.full(5, TRACK), np.zeros(5),
                                  0.2, 0.45, 0.2) is None


def test_cruise_trigger_matches_the_batch_rule_one_sample_at_a_time():
    t = np.arange(0.0, 8.0, 0.02)
    u = np.full_like(t, 0.30)
    mode = np.full_like(t, TRACK)
    seg = np.full_like(t, -1.0)
    seg[t >= 2.0] = 0.0
    # the turn onto the pipe restarts the interval; a later hole is not required
    mode[(t >= 2.0) & (t < 2.3)] = TURN
    batch = sustained_cruise_index(t, u, mode, seg, 0.2, 0.45, 1.0)
    trig = CruiseTrigger(0.2, 0.45, 1.0)
    live = None
    for i in range(t.size):
        if trig.add(float(t[i]), float(u[i]), float(mode[i]), float(seg[i])) is not None:
            live = i
            break
    assert live == batch
    # tracking resumes at t=2.3, so one sustained second completes at t=3.3
    assert t[live] == pytest.approx(3.3, abs=0.021)
    early = CruiseTrigger(0.2, 0.45, 1.0)
    for i in range(int(np.searchsorted(t, 2.0))):
        assert early.add(float(t[i]), float(u[i]), float(mode[i]), float(seg[i])) is None


def test_disable_is_coasting_and_stop_is_braking():
    t = np.arange(0.0, 12.0, 0.02)
    x = 0.3 * t
    coast_u = np.where(t < 2.0, 0.3, 0.3 - 0.015 * (t - 2.0))
    coast_f = np.where(t < 2.5, 4.0, 0.0)
    coast = coast_metrics(t, x, np.zeros_like(t), np.full_like(t, -8.5), coast_u, coast_f, 2.0)
    assert coast['speed_at_command'] == pytest.approx(0.3)
    assert coast['x_at_command'] == pytest.approx(0.6, abs=0.02)
    assert coast['max_abs_force'] == pytest.approx(0.0)
    assert coast['speed_drop'] == pytest.approx(0.15, abs=0.01)
    assert coast['final_speed'] > 0.02
    assert coast['coast_distance'] > 0.5
    brake_u = np.where(t < 2.0, 0.3, np.maximum(0.3 * np.exp(-(t - 2.0) / 0.4), 0.0))
    brake_f = np.where(t < 2.0, 4.0, -8.0)
    data = blank(len(t), u=brake_u, x=x, cmd_fx=brake_f)
    data[:, COLUMNS.index('t')] = t
    stopped = evaluate({'events': [{}], 'evaluate': [{'type': 'stop', 'event': 0}]},
                       DEFAULTS, data, {0: 2.0}, {}, 0.0)
    assert stopped['stop.stop_time'] < 6.0
    assert stopped['stop.x_at_command'] == pytest.approx(0.6, abs=0.02)
    braking = coast_metrics(t, x, np.zeros_like(t), np.zeros_like(t), brake_u, brake_f, 2.0)
    assert braking['max_abs_force'] == pytest.approx(8.0)
    missing = evaluate({'events': [{}], 'evaluate': [{'type': 'coast', 'event': 0}]},
                       DEFAULTS, data, {}, {}, 0.0)
    assert math.isnan(missing['coast.speed_at_command'])
    assert not score(missing, {'coast.speed_at_command': [0.2, 0.45]})[0][3]
