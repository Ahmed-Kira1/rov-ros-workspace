"""Hold-reference and controller-status rules, without Gazebo."""

import math

import pytest

from rov_localization.harness_rules import (
    HOLD_REFERENCE_MIN_SAMPLES,
    HOLD_REFERENCE_WINDOW_S,
    active_phase_failed,
    mean_hold_reference,
    rows_from_activation,
)


def test_reference_window_is_the_predeclared_one_second():
    assert HOLD_REFERENCE_WINDOW_S == 1.0
    assert HOLD_REFERENCE_MIN_SAMPLES == 40


def test_hold_reference_is_the_mean_of_the_fixed_window():
    enable = 15.0
    samples = [(enable - 1.0 + index * 0.02, 8.0 + 0.001 * index) for index in range(50)]
    samples.append((enable - 1.5, 100.0))
    samples.append((enable + 0.02, -100.0))
    samples.append((float('nan'), 8.0))
    mean, count = mean_hold_reference(samples, enable)
    assert count == 50
    assert mean == pytest.approx(sum(8.0 + 0.001 * index for index in range(50)) / 50)


def test_hold_reference_rejects_a_short_window():
    enable = 15.0
    samples = [(enable - 0.5 + index * 0.02, 8.0) for index in range(HOLD_REFERENCE_MIN_SAMPLES - 1)]
    with pytest.raises(ValueError, match='filtered-depth samples'):
        mean_hold_reference(samples, enable)


def test_hold_reference_has_no_ground_truth_input():
    samples = [(14.0 + index * 0.02, 7.99) for index in range(40)]
    mean, count = mean_hold_reference(samples, 15.0)
    assert count == 40
    assert mean == pytest.approx(7.99)
    assert math.isfinite(mean)


def test_idle_at_the_activation_timestamp_is_not_an_active_failure():
    rows = [
        {'time': 15.0, 'status': 'IDLE'},
        {'time': 15.0, 'status': 'ACTIVE'},
        {'time': 15.1, 'status': 'ACTIVE'},
    ]
    assert rows_from_activation(rows) == rows[1:]
    assert active_phase_failed(rows) is False


def test_fault_after_activation_fails_even_if_active_returns():
    rows = [
        {'time': 15.0, 'status': 'IDLE'},
        {'time': 15.0, 'status': 'ACTIVE'},
        {'time': 18.4, 'status': 'FAULT: state is 0.28 s old'},
        {'time': 20.0, 'status': 'ACTIVE'},
    ]
    assert active_phase_failed(rows) is True


def test_statuses_before_activation_do_not_fail_the_active_phase():
    rows = [
        {'time': 4.0, 'status': 'WAITING: no simulation clock yet'},
        {'time': 5.0, 'status': 'IDLE'},
    ]
    assert rows_from_activation(rows) == []
    assert active_phase_failed(rows) is False
