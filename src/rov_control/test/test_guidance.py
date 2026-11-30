"""Guidance law: legs, line-of-sight geometry, speed schedule and mode changes."""

import math

import numpy as np
import pytest

from rov_control.guidance import (ABORTED, ALIGN, BRAKE, DONE, TRACK, TURN, GuidanceConfig,
                                  WaypointFollower, make_legs)
from rov_control.nav_state import NavState

PATH = np.array([[0.0, 0.0, -8.0], [10.0, 0.0, -8.0], [10.0, 10.0, -8.0]])


def nav(x=0.0, y=0.0, z=-8.0, yaw=0.0, u=0.0, r=0.0, t=0.0):
    return NavState(t, 'world', x, y, z, 0.0, 0.0, yaw, u, 0.0, 0.0, r)


def test_legs_mark_sharp_and_gentle_bends():
    zig = [[0, 0, -8], [10, 0, -8], [20, 2, -8], [20, 12, -8]]
    legs = make_legs(zig, math.radians(30), 0.2)
    assert [leg.stop_at_end for leg in legs] == [False, True, True]
    assert math.degrees(legs[0].turn_to_next) == pytest.approx(11.31, abs=0.01)


def test_vertical_leg_detected():
    legs = make_legs([[0, 0, -8], [0, 0.1, -6], [5, 0, -6]], math.radians(30), 0.2)
    assert legs[0].vertical and legs[0].stop_at_end
    assert not legs[1].vertical


def test_los_heading_turns_back_towards_the_path():
    f = WaypointFollower(PATH)
    f.start(nav(y=1.0), 'join_nearest')
    s, e, psi, depth = f.leg_frame(f.legs[0], nav(x=3.0, y=1.0))
    assert (s, e) == pytest.approx((3.0, 1.0))
    assert psi == pytest.approx(-math.atan(1.0 / 2.0))   # left of the path: steer right
    assert depth == pytest.approx(8.0)


def test_heading_gate():
    f = WaypointFollower(PATH)
    assert f.heading_gate(math.radians(5)) == 1.0
    assert f.heading_gate(math.radians(20)) == pytest.approx(0.5)
    assert f.heading_gate(math.radians(-40)) == 0.0


def test_braking_profile_before_a_stop_point():
    f = WaypointFollower(PATH)
    leg = make_legs(PATH, math.radians(30), 0.2)[0]
    assert f.speed_command(leg, 8.0, 0.0) == pytest.approx(0.3)
    assert f.speed_command(leg, 0.4, 0.0) == pytest.approx(0.1)
    assert f.speed_command(leg, 0.0, 0.0) == pytest.approx(0.03)


def test_slope_caps_speed():
    f = WaypointFollower(PATH)
    leg = make_legs([[0, 0, -5], [3, 0, -8.5]], math.radians(30), 0.2)[0]
    assert f.speed_command(leg, 3.0, 0.0) == pytest.approx(0.2 * 3 / 3.5)


def test_mode_sequence_on_an_l_route():
    f = WaypointFollower(PATH)
    f.start(nav(yaw=math.pi), 'join_nearest')        # facing away from the path
    out = f.update(nav(yaw=math.pi))
    assert f.mode == ALIGN and out['surge'] == 0.0 and out['heading'] == pytest.approx(0.0)
    f.update(nav())
    assert f.mode == TRACK
    out = f.update(nav(x=5.0, u=0.3))
    assert out['surge'] == pytest.approx(0.3)
    f.update(nav(x=9.9, u=0.03))                     # within arrive_distance of the vertex
    assert f.mode == TURN
    out = f.update(nav(x=9.9, yaw=0.0))
    # next leg heads north; 0.1 m left of it -> LOS correction to the right
    assert out['surge'] == 0.0
    assert out['heading'] == pytest.approx(math.pi / 2 - math.atan(0.1 / 2.0))
    f.update(nav(x=10.0, y=0.0, yaw=math.pi / 2))
    assert f.mode == TRACK
    f.update(nav(x=10.0, y=9.9, yaw=math.pi / 2, u=0.03))
    assert f.mode == BRAKE
    f.update(nav(x=10.0, y=10.0, yaw=math.pi / 2, u=0.0))
    assert f.mode == DONE and f.end_error == pytest.approx(0.0)


def test_approach_leg_added_when_away_from_the_start():
    f = WaypointFollower(PATH)
    f.start(nav(x=-3.0), 'approach')
    assert f.legs[0].index == -1 and len(f.legs) == 3
    f.start(nav(x=0.2), 'approach')
    assert f.legs[0].index == 0 and len(f.legs) == 2


def test_abort_on_cross_track_and_stop_request():
    f = WaypointFollower(PATH)
    f.start(nav(), 'join_nearest')
    f.update(nav())
    out = f.update(nav(x=5.0, y=3.5))
    assert f.mode == ABORTED and 'cross-track' in f.reason and out['surge'] == 0.0
    f.start(nav(), 'join_nearest')
    f.update(nav())
    f.stop()
    assert f.update(nav(x=1.0))['surge'] == 0.0 and f.status == 'ABORTED: stop requested'


def test_leg_timeout():
    f = WaypointFollower(PATH, GuidanceConfig(leg_timeout_margin=0.0))
    f.start(nav(), 'join_nearest')
    f.update(nav())
    f.update(nav(x=1.0, t=10.0 / 0.3 * 2.0 + 1.0))
    assert f.mode == ABORTED and 'longer' in f.reason


def test_unknown_start_mode():
    with pytest.raises(ValueError):
        WaypointFollower(PATH).start(nav(), 'teleport')
