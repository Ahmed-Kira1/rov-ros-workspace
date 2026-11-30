"""Route (pipeline schematic) loading and validation."""

import os

import numpy as np
import pytest

from rov_control.route import load_route, parse_route, validate_route

ROUTES = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'routes')


def route_dict(**kw):
    data = {'format': 'rov_pipeline_route/1', 'frame_id': 'world', 'units': 'm',
            'pipe_diameter': 0.3, 'centerline': [[-2.0, 0.0, -9.85], [18.0, 0.0, -9.85]]}
    data.update(kw)
    return data


def test_valid_route():
    r = validate_route(parse_route(route_dict()))
    assert r.frame_id == 'world'
    assert r.centerline.shape == (2, 3)


@pytest.mark.parametrize('change, message', [
    ({'frame_id': ''}, 'frame_id'),
    ({'units': 'ft'}, 'units'),
    ({'format': 'other/1'}, 'format'),
    ({'centerline': [[0, 0, -9]]}, 'two'),
    ({'centerline': [[0, 0], [1, 1]]}, 'x, y, z'),
    ({'centerline': [[0, 0, -9], [0.1, 0, -9]]}, 'minimum'),
    ({'centerline': [[0, 0, -9], [float('nan'), 0, -9]]}, 'non-finite'),
    ({'centerline': [[0, 0, -9], [25, 0, -9]]}, 'geofence'),
    ({'pipe_diameter': -1.0}, 'positive'),
])
def test_invalid_routes_are_rejected(change, message):
    with pytest.raises(ValueError, match=message):
        validate_route(parse_route(route_dict(**change)))


def test_missing_diameter_rejected():
    data = route_dict()
    del data['pipe_diameter']
    with pytest.raises(ValueError, match='pipe_diameter'):
        parse_route(data)


def test_yaml_and_csv_files_agree():
    a = load_route(os.path.join(ROUTES, 'classic_pipeline.yaml'))
    b = load_route(os.path.join(ROUTES, 'classic_pipeline.csv'))
    assert a.frame_id == b.frame_id == 'world'
    assert a.pipe_diameter == b.pipe_diameter == pytest.approx(0.30)
    np.testing.assert_allclose(a.centerline, b.centerline)
    # the schematic matches the Classic world pipe: axis (-2..18, 0, -9.85)
    np.testing.assert_allclose(a.centerline, [[-2.0, 0.0, -9.85], [18.0, 0.0, -9.85]])


def test_all_shipped_routes_load():
    files = [f for f in os.listdir(ROUTES) if f.endswith(('.yaml', '.csv'))]
    assert len(files) >= 5
    for f in files:
        load_route(os.path.join(ROUTES, f))


def test_csv_without_frame_rejected(tmp_path):
    p = tmp_path / 'bad.csv'
    p.write_text('# pipe_diameter: 0.3\nx,y,z\n0,0,-9\n5,0,-9\n')
    with pytest.raises(ValueError, match='frame_id'):
        load_route(str(p))
