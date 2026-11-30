"""Centerline -> inspection path (camera standoff geometry)."""

import math

import numpy as np
import pytest

from rov_control.inspection_path import (CameraMount, InspectionConfig, inspection_path,
                                         standoff_geometry, validate_path)
from rov_control.route import parse_route


def route(points, diameter=0.3):
    return parse_route({'frame_id': 'world', 'pipe_diameter': diameter, 'centerline': points})


@pytest.fixture
def camera(vehicle_params):
    return CameraMount.from_vehicle(vehicle_params)


def test_camera_mount_from_vehicle(camera):
    assert camera.x == pytest.approx(0.21)
    assert camera.z == pytest.approx(0.03)
    assert math.degrees(camera.pitch) == pytest.approx(30.0, abs=1e-3)


def test_standoff_geometry(camera):
    altitude, lookahead = standoff_geometry(camera, 2.5)
    assert altitude == pytest.approx(2.5 * 0.5 - 0.03, abs=1e-4)          # 1.22 m
    assert lookahead == pytest.approx(0.21 + 2.5 * math.sqrt(3) / 2, abs=1e-4)  # 2.375 m


def test_classic_pipe_path(camera):
    path, info = inspection_path(route([[-2, 0, -9.85], [18, 0, -9.85]]), camera)
    z = -9.85 + 0.15 + info['altitude']
    np.testing.assert_allclose(path, [[-2 - info['lookahead'], 0, z],
                                      [18 - info['lookahead'], 0, z]], atol=1e-9)
    assert path[0, 0] == pytest.approx(-4.375, abs=1e-3)
    assert path[1, 0] == pytest.approx(15.625, abs=1e-3)
    assert -z == pytest.approx(8.48, abs=1e-3)
    validate_path(path)


def test_without_lead_the_path_is_above_the_vertices(camera):
    c = [[0, 0, -9.85], [10, 0, -9.85], [10, 10, -9.85]]
    path, info = inspection_path(route(c), camera, InspectionConfig(lead_in_out=False))
    np.testing.assert_allclose(path[:, :2], np.array(c)[:, :2])
    np.testing.assert_allclose(path[:, 2], -9.85 + 0.15 + info['altitude'])


def test_lateral_offset_uses_the_miter_at_corners(camera):
    c = [[0, 0, -9.85], [10, 0, -9.85], [10, 10, -9.85]]   # left turn
    path, _ = inspection_path(route(c), camera,
                              InspectionConfig(lateral_offset=1.0, lead_in_out=False))
    np.testing.assert_allclose(path[0, :2], [0, 1])
    np.testing.assert_allclose(path[1, :2], [9, 1])        # inner corner, 1 m from both legs
    np.testing.assert_allclose(path[2, :2], [9, 10])


def test_lead_out_trims_across_a_vertex(camera):
    c = [[0, 0, -9.85], [10, 0, -9.85], [10, 1.0, -9.85]]
    path, info = inspection_path(route(c), camera)
    # the last 1 m leg is shorter than the look-ahead: it is removed and the
    # first leg is shortened by the rest
    assert len(path) == 2
    assert path[-1, 0] == pytest.approx(10 - (info['lookahead'] - 1.0), abs=1e-9)


def test_rejects_paths_outside_the_envelope(camera):
    shallow = route([[0, 0, -1.5], [10, 0, -1.5]])
    path, _ = inspection_path(shallow, camera)
    with pytest.raises(ValueError, match='envelope'):
        validate_path(path)


def test_rejects_bad_camera_geometry():
    with pytest.raises(ValueError, match='forward and down'):
        standoff_geometry(CameraMount(0.2, 0.0, 0.0), 2.0)
    with pytest.raises(ValueError, match='below the pipe'):
        standoff_geometry(CameraMount(0.2, 0.5, math.radians(30)), 0.5)


def test_short_route_is_shifted_back_not_shortened(camera):
    path, info = inspection_path(route([[0, 0, -9.85], [1.5, 0, -9.85]]), camera)
    np.testing.assert_allclose(path[:, 0], [-info['lookahead'], 1.5 - info['lookahead']])
