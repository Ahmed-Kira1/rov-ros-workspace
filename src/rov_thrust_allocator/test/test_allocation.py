"""Unit tests for the thrust allocation math (no ROS, no simulation).

Expected values are worked out by hand from r x d for the simple_rov layout:
  left  r=(0, +0.18, 0) d=+x -> torque (0, 0, -0.18)
  right r=(0, -0.18, 0) d=+x -> torque (0, 0, +0.18)
  front r=(+0.15, 0, 0) d=+z -> torque (0, -0.15, 0)
  rear  r=(-0.15, 0, 0) d=+z -> torque (0, +0.15, 0)
"""

import os

import numpy as np
import pytest
import yaml

from rov_thrust_allocator.allocation import (AXES, ThrustAllocator, allocation_matrix,
                                             thrusters_from_params)

SIMPLE_ROV = {
    'thrusters': [
        {'name': 'left', 'position': [0.0, 0.18, 0.0], 'axis': [1, 0, 0],
         'min_thrust': -30.0, 'max_thrust': 30.0},
        {'name': 'right', 'position': [0.0, -0.18, 0.0], 'axis': [1, 0, 0],
         'min_thrust': -30.0, 'max_thrust': 30.0},
        {'name': 'front', 'position': [0.15, 0.0, 0.0], 'axis': [0, 0, 1],
         'min_thrust': -30.0, 'max_thrust': 30.0},
        {'name': 'rear', 'position': [-0.15, 0.0, 0.0], 'axis': [0, 0, 1],
         'min_thrust': -30.0, 'max_thrust': 30.0},
    ]
}

EXPECTED_B = np.array([
    [1, 1, 0, 0],
    [0, 0, 0, 0],
    [0, 0, 1, 1],
    [0, 0, 0, 0],
    [0, 0, -0.15, 0.15],
    [-0.18, 0.18, 0, 0],
])


@pytest.fixture
def alloc():
    return ThrustAllocator(thrusters_from_params(SIMPLE_ROV))


def wrench(**kw):
    w = np.zeros(6)
    for key, value in kw.items():
        w[AXES.index(key.replace('_', '.'))] = value
    return w


def test_matrix_from_geometry():
    np.testing.assert_allclose(allocation_matrix(thrusters_from_params(SIMPLE_ROV)), EXPECTED_B)


def test_axis_capability(alloc):
    assert alloc.rank == 4
    assert alloc.axis_capability() == {
        'force.x': 'full', 'force.y': 'none', 'force.z': 'full',
        'torque.x': 'none', 'torque.y': 'full', 'torque.z': 'full',
    }


def test_pure_surge(alloc):
    r = alloc.allocate(wrench(force_x=10.0))
    np.testing.assert_allclose(r.thrusts, [5, 5, 0, 0], atol=1e-12)
    np.testing.assert_allclose(r.unachievable, 0, atol=1e-12)


def test_yaw_sign(alloc):
    # Positive yaw torque (counter-clockwise seen from above): right thruster forward.
    r = alloc.allocate(wrench(torque_z=0.72))
    np.testing.assert_allclose(r.thrusts, [-2, 2, 0, 0], atol=1e-12)


def test_heave_and_pitch(alloc):
    r = alloc.allocate(wrench(force_z=10.0))
    np.testing.assert_allclose(r.thrusts, [0, 0, 5, 5], atol=1e-12)
    # Positive pitch torque (nose down in FLU): rear pushes up, front pushes down.
    r = alloc.allocate(wrench(torque_y=0.3))
    np.testing.assert_allclose(r.thrusts, [0, 0, -1, 1], atol=1e-12)


def test_unsupported_axes_are_reported_not_executed(alloc):
    r = alloc.allocate(wrench(force_x=4.0, force_y=5.0, torque_x=1.0))
    np.testing.assert_allclose(r.thrusts, [2, 2, 0, 0], atol=1e-12)
    np.testing.assert_allclose(r.unachievable, wrench(force_y=5.0, torque_x=1.0), atol=1e-12)
    np.testing.assert_allclose(r.achieved, wrench(force_x=4.0), atol=1e-12)


def test_saturation_scales_uniformly(alloc):
    request = wrench(force_x=100.0, torque_z=3.6)
    r = alloc.allocate(request)
    assert r.saturated
    assert np.max(np.abs(r.thrusts)) == pytest.approx(30.0)
    np.testing.assert_allclose(r.achieved, r.scale * request, atol=1e-9)


def test_round_trip_for_achievable_wrenches(alloc):
    rng = np.random.default_rng(0)
    for _ in range(100):
        w = wrench(force_x=rng.uniform(-20, 20), force_z=rng.uniform(-20, 20),
                   torque_y=rng.uniform(-2, 2), torque_z=rng.uniform(-2, 2))
        r = alloc.allocate(w)
        if not r.saturated:
            np.testing.assert_allclose(r.achieved, w, atol=1e-9)


def test_rejects_non_finite(alloc):
    with pytest.raises(ValueError):
        alloc.allocate([np.nan, 0, 0, 0, 0, 0])
    with pytest.raises(ValueError):
        alloc.allocate([0, 0, np.inf, 0, 0, 0])


def test_rejects_unidirectional_thruster():
    bad = {'thrusters': [dict(SIMPLE_ROV['thrusters'][0], min_thrust=0.0)]}
    with pytest.raises(ValueError):
        thrusters_from_params(bad)


def test_installed_vehicle_file_matches_hand_derivation():
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory('rov_description'),
                            'config', 'simple_rov.yaml')
    except Exception:
        pytest.skip('rov_description is not installed in this environment')
    with open(path) as f:
        params = yaml.safe_load(f)
    np.testing.assert_allclose(allocation_matrix(thrusters_from_params(params)), EXPECTED_B)
