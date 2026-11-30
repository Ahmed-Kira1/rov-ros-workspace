"""Model-in-the-loop route following: controller (surge enabled) + guidance on the
planar model. These are the predictions the Gazebo W-scenarios are compared with."""

import math
import os

import numpy as np
import pytest

from rov_control.depth_heading import ControllerConfig, DepthHeadingController
from rov_control.guidance import MODE_CODES, WaypointFollower
from rov_control.inspection_path import CameraMount, inspection_path, validate_path
from rov_control.metrics import endpoint_metrics, path_metrics, polyline_errors
from rov_control.plant_model import PlantParams, simulate_planar
from rov_control.route import load_route

ROUTES = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'config', 'routes')
DONE, TRACK = MODE_CODES['DONE'], MODE_CODES['TRACK']


@pytest.fixture(scope='module')
def model(vehicle_params):
    return PlantParams.from_vehicle(vehicle_params), CameraMount.from_vehicle(vehicle_params)


def nav_run(model, route, start_mode='approach', duration=300.0):
    plant, camera = model
    path, _ = inspection_path(load_route(os.path.join(ROUTES, route)), camera)
    validate_path(path)
    follower = WaypointFollower(path)
    cfg = ControllerConfig()
    cfg.surge.enabled = True
    done = []

    def guidance(t, nav):
        if follower.mode == 'IDLE':
            follower.start(nav, start_mode)
        return follower.update(nav)

    def stop_when(t, out):
        if out.get('mode') == DONE and not done:
            done.append(t)
        return bool(done) and t > done[0] + 10.0

    r = simulate_planar(DepthHeadingController(cfg), plant, duration, physics_dt=0.002,
                        guidance=guidance, stop_when=stop_when)
    r['t_done'] = done[0] if done else math.nan
    inspecting = (r['g_leg'] >= 0) & (r['g_mode'] == TRACK)
    r['t_insp'] = (r['t'][inspecting][0], r['t'][inspecting][-1])
    return r, path, follower


def inspection_metrics(r, path):
    return path_metrics(r['t'], r['x'], r['y'], r['z'], path, *r['t_insp'])


def test_classic_pipeline_with_approach(model):
    r, path, f = nav_run(model, 'classic_pipeline.yaml')
    assert f.status == 'DONE'
    m = inspection_metrics(r, path)
    assert m['cross_track_rms'] <= 0.05 and m['cross_track_max'] <= 0.1
    assert m['vertical_rms'] <= 0.01
    e = endpoint_metrics(r['t'], r['x'], r['y'], r['z'], r['u'], path, r['t_done'])
    assert e['end_error'] <= 0.3 and e['overshoot_past_end'] <= 0.05
    assert e['drift_after_done'] <= 0.05 and e['speed_after_done'] <= 0.02
    t0, t1 = r['t_insp']
    length = float(np.linalg.norm(path[-1] - path[0]))
    assert (t1 - t0) <= 1.3 * length / 0.3
    steady = (np.abs(r['surge_target'] - 0.3) < 1e-9) & (r['t'] > t0 + 10.0) & (r['t'] < t1 - 10.0)
    assert np.sqrt(np.mean((r['u'][steady] - 0.3) ** 2)) <= 0.005


def test_join_nearest_converges_from_2m_offset(model):
    r, path, f = nav_run(model, 'test_offset.yaml', 'join_nearest')
    assert f.status == 'DONE'
    m = inspection_metrics(r, path)
    assert m['cross_track_max'] == pytest.approx(2.0, abs=0.05)
    assert m['convergence_time'] <= 20.0
    assert m['crossover'] <= 0.1


def test_l_turn_stops_and_turns(model):
    r, path, f = nav_run(model, 'test_l_turn.yaml')
    assert f.status == 'DONE'
    turn = r['g_mode'] == MODE_CODES['TURN']
    assert turn.any()
    assert np.max(np.abs(r['u'][turn])) <= 0.05
    m = inspection_metrics(r, path)
    assert m['cross_track_max'] <= 0.2


def test_zigzag_without_stopping(model):
    r, path, f = nav_run(model, 'test_zigzag.yaml')
    assert f.status == 'DONE'
    # the only TURN is at the end of the approach leg, onto path leg 0
    assert not ((r['g_mode'] == MODE_CODES['TURN']) & (r['g_leg'] >= 1)).any()
    switches = np.nonzero(np.diff(r['g_leg']) > 0)[0]
    switches = [i for i in switches if r['g_leg'][i] >= 0]
    assert len(switches) == 2
    for i in switches:
        w = np.abs(r['t'] - r['t'][i]) < 6.0
        assert np.min(r['u'][w]) >= 0.15
        cross, _, _, _ = polyline_errors(r['x'][w], r['y'][w], r['z'][w], path)
        assert np.max(np.abs(cross)) <= 0.25


def test_slope_depth_tracking(model):
    r, path, f = nav_run(model, 'test_slope.yaml')
    assert f.status == 'DONE'
    m = inspection_metrics(r, path)
    assert m['vertical_rms'] <= 0.03 and m['vertical_max'] <= 0.06
