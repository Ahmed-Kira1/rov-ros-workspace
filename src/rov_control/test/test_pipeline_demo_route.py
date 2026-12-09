"""Short Classic-pipe demo route: inspection path starts at the spawn x."""

import os

import pytest

from rov_control.inspection_path import CameraMount, inspection_path, validate_path
from rov_control.route import load_route

ROUTE = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                     '..', 'config', 'routes', 'pipeline_demo.yaml')
PIPE_X = (-2.0, 18.0)
GEOFENCE = 18.0


def test_pipeline_demo_path_starts_at_spawn_x(vehicle_params):
    route = load_route(ROUTE)
    assert route.frame_id == 'world'
    assert route.pipe_diameter == pytest.approx(0.30)
    assert len(route.centerline) == 4
    for point in route.centerline:
        assert PIPE_X[0] <= point[0] <= PIPE_X[1]
        assert point[1] == pytest.approx(0.0)
        assert point[2] == pytest.approx(-9.85)

    camera = CameraMount.from_vehicle(vehicle_params)
    path, info = inspection_path(route, camera)
    validate_path(path, geofence=GEOFENCE)

    assert len(path) == 4
    assert path[0, 0] == pytest.approx(0.0, abs=0.02)
    assert path[-1, 0] == pytest.approx(14.375 - info['lookahead'], abs=1e-6)
    assert PIPE_X[0] < path[-1, 0] < PIPE_X[1]
    depth = -path[:, 2]
    assert depth == pytest.approx(8.48, abs=0.02)
    assert path[:, 1] == pytest.approx(0.0)
    assert abs(path[:, 0]).max() <= GEOFENCE
    assert abs(path[:, 1]).max() <= GEOFENCE
