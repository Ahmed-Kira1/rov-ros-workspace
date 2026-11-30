"""Waypoint following along an inspection path (no ROS).

The vehicle can surge, heave and yaw but not sway, so it follows the path by
pointing its nose along it (line-of-sight guidance) and driving forward:

  leg k from a to b: course chi = atan2(b_y - a_y, b_x - a_x), length L (horizontal)
  along-track  s = (p - a) . t_hat        cross-track e = t_hat x (p - a)  (left +)
  heading      psi_d = chi - atan(e / Delta)
  depth        path depth at along-track s + depth_lead (default 0: the depth PID
               has integral action, so it follows a slow ramp without lag, and a
               lead would only add a constant offset of slope * lead)
  speed        u_d = min(cruise, slope cap, corner cap, braking cap) * g(heading error)
               braking cap = max(min_speed, brake_gain * distance to the stop point)
               g = 1 below heading_full, 0 above heading_zero, linear between

Corners: a bend of at most gentle_turn is taken without stopping (switch to the
next leg switch_distance before the vertex, speed capped at corner_speed). A
sharper bend is a stop point: brake to the vertex, TURN in place, continue.
Legs with less than vertical_leg of horizontal length only change depth.

Modes: IDLE -> ALIGN -> TRACK <-> TURN -> BRAKE -> DONE, and ABORTED.
Setpoints: depth [m, down], heading [rad, ENU yaw], surge [m/s]; None = no change.
"""

import math
from dataclasses import dataclass

import numpy as np

from rov_control.geometry import wrap_angle

IDLE, ALIGN, TRACK, TURN, BRAKE, DONE, ABORTED = (
    'IDLE', 'ALIGN', 'TRACK', 'TURN', 'BRAKE', 'DONE', 'ABORTED')
MODES = (IDLE, ALIGN, TRACK, TURN, BRAKE, DONE, ABORTED)
MODE_CODES = {m: i for i, m in enumerate(MODES)}


@dataclass
class GuidanceConfig:
    cruise_speed: float = 0.3          # [m/s]
    lookahead: float = 2.0             # LOS look-ahead Delta [m]
    depth_lead: float = 0.0            # depth target taken this far ahead [m]
    gentle_turn: float = math.radians(30.0)
    switch_distance: float = 1.0       # gentle bends: switch legs this far before the vertex [m]
    corner_speed: float = 0.2          # gentle bends: speed cap within corner_zone [m/s]
    corner_zone: float = 2.0           # [m]
    min_speed: float = 0.03            # floor of the braking profile [m/s]
    brake_gain: float = 0.25           # braking profile u <= gain * distance [1/s]
    arrive_distance: float = 0.15      # a stop point is reached this close (along-track) [m]
    heading_full: float = math.radians(10.0)
    heading_zero: float = math.radians(30.0)
    turn_tolerance: float = math.radians(5.0)
    turn_rate_tolerance: float = 0.05  # [rad/s]
    max_vertical_rate: float = 0.2     # 0.8 x depth setpoint_rate [m/s]
    vertical_leg: float = 0.2          # horizontal length below which a leg is vertical [m]
    depth_tolerance: float = 0.1       # [m]
    end_tolerance: float = 0.3         # end-point acceptance, horizontal [m]
    stop_speed: float = 0.02           # [m/s]
    max_cross_track: float = 3.0       # ABORT above this [m]
    leg_timeout_factor: float = 2.0    # leg time limit = factor * L / cruise + margin [s]
    leg_timeout_margin: float = 60.0
    min_approach: float = 0.5          # approach legs shorter than this are skipped [m]
    surface_z: float = 0.0


@dataclass
class Leg:
    a: np.ndarray
    b: np.ndarray
    index: int            # index in the inspection path, -1 for the approach leg
    course: float
    length: float         # horizontal [m]
    vertical: bool
    stop_at_end: bool = True
    turn_to_next: float = 0.0


def make_legs(points, gentle_turn, vertical_leg, first_index=0):
    legs = []
    for i in range(len(points) - 1):
        a, b = np.asarray(points[i], float), np.asarray(points[i + 1], float)
        h = math.hypot(b[0] - a[0], b[1] - a[1])
        course = math.atan2(b[1] - a[1], b[0] - a[0]) if h >= vertical_leg else math.nan
        legs.append(Leg(a, b, first_index + i, course, h, h < vertical_leg))
    for k, leg in enumerate(legs):
        nxt = legs[k + 1] if k + 1 < len(legs) else None
        if nxt is None or leg.vertical or nxt.vertical:
            leg.stop_at_end = True
            continue
        leg.turn_to_next = wrap_angle(nxt.course - leg.course)
        leg.stop_at_end = abs(leg.turn_to_next) > gentle_turn
    return legs


class WaypointFollower:

    def __init__(self, path, config=None):
        self.path = np.asarray(path, dtype=float)
        if self.path.ndim != 2 or self.path.shape[1] != 3 or len(self.path) < 2:
            raise ValueError('path must be (M >= 2, 3)')
        self.config = config or GuidanceConfig()
        self.legs = []
        self.k = 0
        self.mode = IDLE
        self.reason = ''
        self.hold_heading = 0.0
        self.leg_start = 0.0
        self.end_error = math.nan
        self.out = {}

    # ------------------------------------------------------------- commands
    def start(self, nav, start_mode='approach'):
        c = self.config
        path_legs = make_legs(self.path, c.gentle_turn, c.vertical_leg)
        p = np.array([nav.x, nav.y, nav.z])
        if start_mode == 'approach':
            first = self.path[0]
            gap = math.hypot(first[0] - p[0], first[1] - p[1])
            legs = path_legs
            if gap >= c.min_approach or abs(first[2] - p[2]) > c.depth_tolerance:
                approach = make_legs([p, first], c.gentle_turn, c.vertical_leg, first_index=-1)
                legs = approach + path_legs
            self.legs, self.k = legs, 0
        elif start_mode == 'join_nearest':
            self.legs = path_legs
            self.k = self.nearest_leg(p)
        else:
            raise ValueError(f'unknown start_mode {start_mode!r} (approach or join_nearest)')
        self.mode, self.reason = ALIGN, ''
        self.hold_heading = nav.yaw
        self.leg_start = nav.stamp
        self.end_error = math.nan
        if self.legs[self.k].vertical:
            self.mode = TRACK

    def stop(self, reason='stop requested'):
        self.abort(reason)

    def abort(self, reason):
        if self.mode not in (IDLE, DONE, ABORTED):
            self.mode, self.reason = ABORTED, reason

    def nearest_leg(self, p):
        best, best_k = math.inf, 0
        for k in range(len(self.path) - 1):
            a, b = self.path[k], self.path[k + 1]
            d = b[:2] - a[:2]
            h2 = float(d @ d)
            f = 0.0 if h2 < 1e-12 else min(max(float((p[:2] - a[:2]) @ d) / h2, 0.0), 1.0)
            dist = float(np.linalg.norm(p[:2] - (a[:2] + f * d)))
            if dist < best - 1e-9:
                best, best_k = dist, k
        return best_k

    # -------------------------------------------------------------- geometry
    def leg_frame(self, leg, nav):
        """(along-track, cross-track, LOS heading, depth target) for a leg."""
        c = self.config
        if leg.vertical:
            return 0.0, 0.0, self.hold_heading, c.surface_z - leg.b[2]
        t = np.array([math.cos(leg.course), math.sin(leg.course)])
        rel = np.array([nav.x - leg.a[0], nav.y - leg.a[1]])
        s = float(rel @ t)
        e = float(t[0] * rel[1] - t[1] * rel[0])
        psi = wrap_angle(leg.course - math.atan2(e, c.lookahead))
        f = min(max((s + c.depth_lead) / leg.length, 0.0), 1.0)
        z = leg.a[2] + f * (leg.b[2] - leg.a[2])
        return s, e, psi, c.surface_z - z

    def heading_gate(self, err):
        c = self.config
        err = abs(err)
        if err <= c.heading_full:
            return 1.0
        if err >= c.heading_zero:
            return 0.0
        return (c.heading_zero - err) / (c.heading_zero - c.heading_full)

    def speed_command(self, leg, remaining, heading_error):
        c = self.config
        u = c.cruise_speed
        dz = abs(leg.b[2] - leg.a[2])
        if dz > 1e-6:
            u = min(u, c.max_vertical_rate * leg.length / dz)
        if leg.stop_at_end:
            u = min(u, max(c.min_speed, c.brake_gain * remaining))
        elif remaining < c.corner_zone:
            u = min(u, c.corner_speed)
        return u * self.heading_gate(heading_error)

    # ---------------------------------------------------------------- update
    def update(self, nav):
        """One guidance step. Returns a dict of setpoints and diagnostics."""
        c = self.config
        out = {'depth': None, 'heading': None, 'surge': 0.0, 'leg': math.nan,
               'cross_track': math.nan, 'along_track': math.nan, 'remaining': math.nan,
               'heading_error': math.nan, 'end_error': self.end_error}
        if self.mode in (IDLE, ABORTED):
            out['surge'] = 0.0 if self.mode == ABORTED else None
            return self.finish(out)
        leg = self.legs[self.k]
        s, e, psi_d, depth = self.leg_frame(leg, nav)
        remaining = leg.length - s
        heading_err = wrap_angle(psi_d - nav.yaw)
        out.update(leg=leg.index, cross_track=e, along_track=s, remaining=remaining,
                   heading_error=heading_err, depth=depth)

        if self.mode == TRACK and not leg.vertical:
            limit = c.leg_timeout_factor * leg.length / max(c.cruise_speed, 1e-3) \
                + c.leg_timeout_margin
            if abs(e) > c.max_cross_track:
                self.abort(f'cross-track error {e:.2f} m above {c.max_cross_track} m')
            elif nav.stamp - self.leg_start > limit:
                self.abort(f'leg {leg.index} took longer than {limit:.0f} s')
            if self.mode == ABORTED:
                out.update(depth=None, surge=0.0)
                return self.finish(out)

        if self.mode == ALIGN:
            out.update(heading=psi_d, surge=0.0)
            if abs(heading_err) < c.turn_tolerance and abs(nav.yaw_rate) < c.turn_rate_tolerance:
                self.enter_track(nav)
        elif self.mode == TRACK and leg.vertical:
            out.update(heading=self.hold_heading, surge=0.0)
            if abs((c.surface_z - nav.z) - depth) < c.depth_tolerance:
                self.leg_done(nav)
        elif self.mode == TRACK:
            out.update(heading=psi_d, surge=self.speed_command(leg, remaining, heading_err))
            self.hold_heading = leg.course
            if leg.stop_at_end and remaining <= c.arrive_distance:
                self.leg_done(nav)
            elif not leg.stop_at_end and remaining <= c.switch_distance:
                self.k += 1
                self.leg_start = nav.stamp
        elif self.mode == TURN:
            nxt = self.legs[self.k]
            _, _, psi_next, depth_next = self.leg_frame(nxt, nav)
            err = wrap_angle(psi_next - nav.yaw)
            out.update(heading=psi_next, depth=depth_next, surge=0.0, heading_error=err)
            if abs(err) < c.turn_tolerance and abs(nav.yaw_rate) < c.turn_rate_tolerance:
                self.enter_track(nav)
        elif self.mode == BRAKE:
            end = self.legs[-1].b
            out.update(heading=self.hold_heading, depth=c.surface_z - end[2], surge=0.0)
            depth_err = (c.surface_z - nav.z) - (c.surface_z - end[2])
            if abs(nav.u) < c.stop_speed and abs(depth_err) < c.depth_tolerance:
                self.end_error = math.hypot(nav.x - end[0], nav.y - end[1])
                self.mode = DONE
                if self.end_error > c.end_tolerance:
                    self.reason = f'stopped {self.end_error:.2f} m from the end point'
        elif self.mode == DONE:
            end = self.legs[-1].b
            out.update(heading=self.hold_heading, depth=c.surface_z - end[2], surge=0.0)
        out['end_error'] = self.end_error
        return self.finish(out)

    def enter_track(self, nav):
        self.mode = TRACK
        self.leg_start = nav.stamp

    def leg_done(self, nav):
        if self.k + 1 >= len(self.legs):
            self.mode = BRAKE
            return
        self.k += 1
        self.leg_start = nav.stamp
        self.mode = TRACK if self.legs[self.k].vertical else TURN

    def finish(self, out):
        out['mode'] = MODE_CODES[self.mode]
        self.out = out
        return out

    @property
    def status(self):
        return f'{self.mode}: {self.reason}' if self.reason else self.mode
