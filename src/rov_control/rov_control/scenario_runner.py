"""Run closed-loop test scenarios in Gazebo Classic and score them.

Usage:
  ros2 run rov_control scenario_runner --list
  ros2 run rov_control scenario_runner T2a_depth_step_up_1m T3a_heading_step_45 [--repeat 3]
  ros2 run rov_control scenario_runner all --out ~/underwater_ws/log/control_tests

Needs the simulation, allocator, state source and controller running
(ros2 launch rov_control control_classic.launch.py). Route scenarios (W*) also
need the waypoint follower, so use navigation_classic.launch.py for those.
Evaluation uses /rov/odometry/ground_truth directly, never /rov/state, so a
future estimator is scored against the simulator truth. The ground-truth twist
in Classic is in the world frame; the recorded surge speed u is that twist
rotated into the body frame.

Writes one CSV per run and summary.csv (scenario, run, metric, value, limit, pass).
"""

import argparse
import csv
import math
import os
import time
from collections import deque

import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from gazebo_msgs.srv import ApplyLinkWrench
from gazebo_msgs.srv import LinkRequest
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, SetParameters
from rclpy.node import Node
from rclpy.parameter import Parameter as RclpyParameter
from rclpy.utilities import remove_ros_args
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import Empty, SetBool, Trigger

from rov_control.depth_heading import DEBUG_FIELDS
from rov_control.geometry import quat_to_rpy, rotation_matrix, wrap_angle
from rov_control.guidance import MODE_CODES
from rov_control.inspection_path import CameraMount, inspection_path
from rov_control.metrics import (CruiseTrigger, coast_metrics, disable_assessment,
                                 disturbance_metrics, done_transition_stamp, endpoint_metrics,
                                 hold_metrics, path_metrics, reference_at, speed_metrics,
                                 steady_tracking_mask, step_metrics, stop_metrics,
                                 tracking_speed_parts)
from rov_control.route import load_route
from rov_control.wrench_budget import load_vehicle_params

THRUST_COLUMNS = ('thrust_left', 'thrust_right', 'thrust_front', 'thrust_rear')
COLUMNS = ('t', 'x', 'y', 'z', 'depth', 'roll', 'pitch', 'yaw',
           'depth_target', 'depth_ref', 'heading_target', 'heading_ref',
           'cmd_fz', 'cmd_mz', 'ach_fz', 'ach_mz', 'depth_saturated', 'heading_saturated',
           'dist_fz', 'dist_mz', 'active',
           'u', 'surge_target', 'surge_ref', 'cmd_fx', 'ach_fx',
           'nav_mode', 'cross_track', 'along_track', 'segment', 'dist_fx') + THRUST_COLUMNS


def wrench_array(msg):
    return np.array([msg.force.x, msg.force.y, msg.force.z,
                     msg.torque.x, msg.torque.y, msg.torque.z])


def to_parameter_value(value):
    if isinstance(value, bool):
        return ParameterValue(type=ParameterType.PARAMETER_BOOL, bool_value=value)
    if isinstance(value, str):
        return ParameterValue(type=ParameterType.PARAMETER_STRING, string_value=value)
    if isinstance(value, int):
        value = float(value)
    return ParameterValue(type=ParameterType.PARAMETER_DOUBLE, double_value=float(value))


def from_parameter_value(pv):
    return RclpyParameter.from_parameter_msg(Parameter(name='x', value=pv)).value


class ScenarioRunner(Node):

    def __init__(self, model='rov', controller='depth_heading_controller',
                 follower='waypoint_follower', surface_z=0.0):
        super().__init__('scenario_runner',
                         parameter_overrides=[RclpyParameter('use_sim_time', value=True)])
        self.model = model
        self.surface_z = surface_z
        self.odom = None
        self.cmd = None
        self.recent_cmds = deque(maxlen=10)
        self.achieved = None
        self.debug = None
        self.status = ''
        self.nav_status = ''
        self.nav_debug = {}
        self.t0 = None
        self.t_done = None
        self._assoc = None
        self.max_alloc_mismatch = 0.0
        self.rows = None
        self.dist = (0.0, 0.0, 0.0)
        self.surge_cmd = None
        self.last_surge_pub = -1.0
        share = get_package_share_directory('rov_control')
        self.routes_dir = os.path.join(share, 'config', 'routes')
        veh = os.path.join(get_package_share_directory('rov_description'),
                           'config', 'simple_rov.yaml')
        self.vehicle = load_vehicle_params(veh)
        self.camera = CameraMount.from_vehicle(self.vehicle)
        self.thrust_names = [entry['name'] for entry in self.vehicle['thrusters']]
        self.thrust_now = {name: math.nan for name in self.thrust_names}
        self.wrench_arrivals = []
        self.thrust_arrivals = []
        self.status_arrivals = []
        self.nav_arrivals = []
        self._odom_stamp = None

        self.create_subscription(Odometry, f'/{model}/odometry/ground_truth', self.on_odom, 50)
        self.create_subscription(Wrench, f'/{model}/cmd_wrench', self.on_cmd, 50)
        for name in self.thrust_names:
            self.create_subscription(
                Float64, f'/{model}/thrusters/{name}/cmd_thrust',
                lambda msg, name=name: self.on_thrust(name, msg), 50)
        self.create_subscription(Wrench, f'/{model}/allocator/achieved_wrench', self.on_achieved, 50)
        self.create_subscription(Float64MultiArray, f'/{model}/controller/debug', self.on_debug, 50)
        self.create_subscription(String, f'/{model}/controller/status', self.on_status, 10)
        self.create_subscription(String, f'/{model}/navigation/status', self.on_nav_status, 10)
        self.create_subscription(Float64MultiArray, f'/{model}/navigation/debug',
                                 self.on_nav_debug, 50)
        self.depth_pub = self.create_publisher(Float64, f'/{model}/control/depth_setpoint', 10)
        self.heading_pub = self.create_publisher(Float64, f'/{model}/control/heading_setpoint', 10)
        self.surge_pub = self.create_publisher(Float64, f'/{model}/control/surge_setpoint', 10)
        self.enable_cli = self.create_client(SetBool, f'/{model}/controller/enable')
        self.nav_start_cli = self.create_client(Trigger, f'/{model}/navigation/start')
        self.nav_stop_cli = self.create_client(Trigger, f'/{model}/navigation/stop')
        self.follower_set_cli = self.create_client(SetParameters, f'/{follower}/set_parameters')
        self.reset_cli = self.create_client(Empty, '/reset_world')
        self.wrench_cli = self.create_client(ApplyLinkWrench, '/apply_link_wrench')
        self.clear_cli = self.create_client(LinkRequest, '/clear_link_wrenches')
        self.set_param_cli = self.create_client(SetParameters, f'/{controller}/set_parameters')
        self.get_param_cli = self.create_client(GetParameters, f'/{controller}/get_parameters')

    # ----------------------------------------------------------- callbacks
    def on_odom(self, msg):
        self.odom = msg
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self._odom_stamp = stamp
        if self._assoc is not None and self.t0 is not None:
            self._assoc.append(('odom', stamp - self.t0))
        if self.rows is None:
            return
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        roll, pitch, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        d = dict(zip(DEBUG_FIELDS, self.debug.data)) if self.debug else {}
        nd = self.nav_debug
        t = stamp - self.t0
        lin = msg.twist.twist.linear
        # Classic p3d twist is in the world frame. u is body forward speed.
        R = rotation_matrix(q.x, q.y, q.z, q.w)
        u_body = float(np.dot(R[:, 0], (lin.x, lin.y, lin.z)))
        self.rows.append((
            t, p.x, p.y, p.z, self.surface_z - p.z, roll, pitch, yaw,
            d.get('depth_target', math.nan), d.get('depth_ref', math.nan),
            d.get('heading_target', math.nan), d.get('heading_ref', math.nan),
            self.cmd.force.z if self.cmd else math.nan, self.cmd.torque.z if self.cmd else math.nan,
            self.achieved.force.z if self.achieved else math.nan,
            self.achieved.torque.z if self.achieved else math.nan,
            d.get('depth_saturated', math.nan), d.get('heading_saturated', math.nan),
            self.dist[0], self.dist[1], float(self.status == 'ACTIVE'),
            u_body, d.get('surge_target', math.nan), d.get('surge_ref', math.nan),
            self.cmd.force.x if self.cmd else math.nan,
            self.achieved.force.x if self.achieved else math.nan,
            nd.get('mode', math.nan), nd.get('cross_track', math.nan),
            nd.get('along_track', math.nan), nd.get('leg', math.nan), self.dist[2],
            *(self.thrust_now.get(name[len('thrust_'):], math.nan) for name in THRUST_COLUMNS)))

    def _note(self, sink, payload):
        if self.rows is None or self.t0 is None or self._odom_stamp is None:
            return
        sink.append((self._odom_stamp - self.t0, payload))

    def on_cmd(self, msg):
        self.cmd = msg
        self.recent_cmds.append(wrench_array(msg))
        self._note(self.wrench_arrivals, (msg.force.x, msg.force.z, msg.torque.z))

    def on_thrust(self, name, msg):
        self.thrust_now[name] = float(msg.data)
        # Same order as THRUST_COLUMNS, so arrivals line up with the recorded samples.
        self._note(self.thrust_arrivals, tuple(
            self.thrust_now.get(column[len('thrust_'):], math.nan) for column in THRUST_COLUMNS))

    def on_achieved(self, msg):
        # Commands and allocator outputs arrive on different topics, so compare
        # with the closest of the last few commands, not only the newest one.
        self.achieved = msg
        if self.recent_cmds and self.rows is not None:
            a = wrench_array(msg)
            mismatch = min(float(np.linalg.norm(a - c)) for c in self.recent_cmds)
            self.max_alloc_mismatch = max(self.max_alloc_mismatch, mismatch)

    def on_debug(self, msg):
        self.debug = msg

    def on_status(self, msg):
        self.status = msg.data
        self._note(self.status_arrivals, msg.data)

    def on_nav_status(self, msg):
        self.nav_status = msg.data
        if self._assoc is not None:
            self._assoc.append(('status', msg.data))
        self._note(self.nav_arrivals, msg.data)

    def on_nav_debug(self, msg):
        if msg.layout.dim and msg.layout.dim[0].label:
            self.nav_debug = dict(zip(msg.layout.dim[0].label.split(','), msg.data))

    # ----------------------------------------------------------- helpers
    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def spin_for(self, seconds):
        end = self.now() + seconds
        while rclpy.ok() and self.now() < end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def wait_until(self, predicate, timeout_wall, what):
        deadline = time.monotonic() + timeout_wall
        while rclpy.ok() and not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError(f'timed out waiting for {what}')
            rclpy.spin_once(self, timeout_sec=0.05)

    def call(self, client, request, timeout_wall=10.0):
        if not client.wait_for_service(timeout_sec=timeout_wall):
            raise RuntimeError(f'service {client.srv_name} not available')
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=timeout_wall)
        if not future.done():
            raise RuntimeError(f'service {client.srv_name} did not answer')
        return future.result()

    def enable(self, on):
        res = self.call(self.enable_cli, SetBool.Request(data=on))
        if on and not res.success:
            raise RuntimeError(f'enable failed: {res.message}')
        return res

    def get_params(self, names):
        res = self.call(self.get_param_cli, GetParameters.Request(names=list(names)))
        return {n: from_parameter_value(v) for n, v in zip(names, res.values)}

    def set_params(self, values, client=None):
        if not values:
            return
        req = SetParameters.Request(parameters=[
            Parameter(name=k, value=to_parameter_value(v)) for k, v in values.items()])
        res = self.call(self.set_param_cli if client is None else client, req)
        bad = [r.reason for r in res.results if not r.successful]
        if bad:
            raise RuntimeError(f'parameter change rejected: {bad}')

    def apply_wrench(self, force, torque, duration):
        req = ApplyLinkWrench.Request()
        req.link_name = f'{self.model}::base_link'
        req.reference_frame = ''
        # gazebo_ros_force_system ends the wrench at start_time + duration; with the
        # default start_time 0 a finite pulse would already be over.
        req.start_time = self.odom.header.stamp
        (req.wrench.force.x, req.wrench.force.y, req.wrench.force.z) = (float(v) for v in force)
        (req.wrench.torque.x, req.wrench.torque.y, req.wrench.torque.z) = (float(v) for v in torque)
        if duration < 0:
            req.duration = Duration(sec=-1, nanosec=0)
        else:
            sec = int(duration)
            req.duration = Duration(sec=sec, nanosec=int(round((duration - sec) * 1e9)))
        res = self.call(self.wrench_cli, req)
        if not res.success:
            raise RuntimeError(f'apply_link_wrench failed: {res.status_message}')

    def clear_wrenches(self):
        self.call(self.clear_cli, LinkRequest.Request(link_name=f'{self.model}::base_link'))

    def publish_setpoints(self, depth=None, heading_deg=None):
        if depth is not None:
            self.depth_pub.publish(Float64(data=float(depth)))
        if heading_deg is not None:
            self.heading_pub.publish(Float64(data=math.radians(float(heading_deg))))

    def inspection_path_for(self, filename):
        path = filename if os.path.isabs(filename) else os.path.join(self.routes_dir, filename)
        points, _ = inspection_path(load_route(path), self.camera)
        return points

    def start_route(self, route_cfg):
        values = {}
        if route_cfg.get('file'):
            values['route_file'] = route_cfg['file']
        if route_cfg.get('start_mode'):
            values['start_mode'] = route_cfg['start_mode']
        self.set_params(values, client=self.follower_set_cli)
        res = self.call(self.nav_start_cli, Trigger.Request())
        if not res.success:
            raise RuntimeError(f'navigation start failed: {res.message}')
        self.wait_until(lambda: self.nav_status.startswith(('ALIGN', 'TRACK', 'TURN')),
                        10.0, f'follower to start (status {self.nav_status!r})')
        return self.inspection_path_for(route_cfg['file'])

    def stop_route(self):
        try:
            self.call(self.nav_stop_cli, Trigger.Request(), timeout_wall=5.0)
        except RuntimeError as exc:
            self.get_logger().warn(f'navigation stop failed: {exc}')

    def _references_ready(self, scenario, defaults):
        if self.debug is None or self.odom is None:
            return False
        d = dict(zip(DEBUG_FIELDS, self.debug.data))
        p, q = self.odom.pose.pose.position, self.odom.pose.pose.orientation
        _, _, yaw = quat_to_rpy(q.x, q.y, q.z, q.w)
        depth = self.surface_z - p.z
        initial = scenario.get('initial') or {}
        if 'depth' in initial:
            depth = float(initial['depth'])
        if 'heading_deg' in initial:
            yaw = math.radians(float(initial['heading_deg']))
        return references_match(
            d.get('depth_target'), d.get('heading_target'), d.get('surge_target'),
            depth, yaw, 0.0, depth_tol=float(defaults['depth_band']),
            heading_tol=math.radians(float(defaults['heading_band'])))

    def _wait_for_initial_references(self, scenario, defaults):
        """Drop the previous scenario's debug and wait for this run's hold targets."""
        self.debug = None
        deadline = time.monotonic() + 10.0
        while rclpy.ok():
            if self._references_ready(scenario, defaults):
                return
            if time.monotonic() > deadline:
                d = dict(zip(DEBUG_FIELDS, self.debug.data)) if self.debug else {}
                raise RuntimeError(
                    'timed out waiting for initial controller references '
                    f'(depth_target={d.get("depth_target")}, '
                    f'heading_target={d.get("heading_target")}, '
                    f'surge_target={d.get("surge_target")})')
            rclpy.spin_once(self, timeout_sec=0.05)

    def _tracking_cruise_index(self, event):
        """Index of the new row that completes this event's cruise interval.

        State is kept across callbacks and only new rows are examined, so the
        check does not copy the whole recording on every spin.
        """
        if not self.rows:
            return None
        key = event['index']
        trig = self._cruise_triggers.get(key)
        if trig is None:
            low, high = event.get('speed', (0.2, 0.45))
            trig = CruiseTrigger(float(low), float(high), float(event.get('sustain', 1.0)))
            self._cruise_triggers[key] = trig
            self._cruise_pos[key] = 0
        cols = tuple(COLUMNS.index(name) for name in ('t', 'u', 'nav_mode', 'segment'))
        pos = self._cruise_pos[key]
        hit = None
        while pos < len(self.rows):
            row = self.rows[pos]
            if trig.add(*(row[i] for i in cols)) is not None:
                hit = pos
                pos += 1
                break
            pos += 1
        self._cruise_pos[key] = pos
        return hit

    # ----------------------------------------------------------- one run
    def run(self, scenario, defaults):
        self.wait_until(lambda: self.now() > 0.0 and self.odom is not None, 30.0,
                        'simulation clock and ground truth')
        self.enable(False)
        self.clear_wrenches()
        self.spin_for(1.0)  # let the cleared wrenches and the zero thrust take effect
        self.call(self.reset_cli, Empty.Request())
        self.spin_for(scenario.get('settle', defaults['settle']))
        self.wait_until(lambda: self.status in ('IDLE', 'ACTIVE'), 10.0,
                        f'controller IDLE (status: {self.status!r})')
        self.enable(True)
        self.wait_until(lambda: self.status == 'ACTIVE', 5.0, 'controller ACTIVE')

        initial = scenario.get('initial')
        if initial:
            self.publish_setpoints(initial.get('depth'), initial.get('heading_deg'))
            self.spin_for(initial['wait'])

        params = scenario.get('params', {})
        original = self.get_params(params.keys()) if params else {}
        self.set_params(params)

        route_cfg = scenario.get('route')
        record_after = float(route_cfg.get('record_after', 12.0)) if route_cfg else None

        events = [dict(e, index=i) for i, e in enumerate(scenario.get('events', []))]
        timed, conditional = [], []
        for e in events:
            if e.get('when'):
                conditional.append(e)
            elif 'at' in e:
                timed.append(e)
            else:
                raise ValueError(f'event {e["index"]} needs at or when')
        pending = sorted(timed, key=lambda e: e['at'])
        fired = {}
        dist_end = None
        self.surge_cmd = None
        self.last_surge_pub = -1.0
        self.t_done = None
        self.t_terminal = None
        self._assoc = None
        self._cruise_triggers = {}
        self._cruise_pos = {}
        self.max_alloc_mismatch, self.dist = 0.0, (0.0, 0.0, 0.0)
        self.rows = None
        route_path = None
        try:
            self._wait_for_initial_references(scenario, defaults)
            if route_cfg:
                route_path = self.start_route(route_cfg)
            self.t0 = self.now()
            # Status text has no header. The DONE stamp is the newest odometry
            # header stamp when that text first arrives (see done_transition_stamp).
            # self.now() is /clock, which steps by 0.1 s and is only used to decide
            # how long to keep recording.
            self._assoc = []
            self.rows = []
            self.wrench_arrivals = []
            self.thrust_arrivals = []
            self.status_arrivals = []
            self.nav_arrivals = []

            def dispatch(e, t_event):
                nonlocal dist_end
                fired[e['index']] = t_event
                if 'force' in e:
                    self.apply_wrench(e['force'], e['torque'], e['duration'])
                    self.dist = (e['force'][2], e['torque'][2], e['force'][0])
                    dist_end = math.inf if e['duration'] < 0 else t_event + e['duration']
                if 'surge' in e:
                    self.surge_cmd = float(e['surge'])
                    self.last_surge_pub = -1.0
                if e.get('surge_silence'):
                    self.surge_cmd = None
                if e.get('nav_stop'):
                    self.stop_route()
                if e.get('disable'):
                    self.enable(False)
                depth = e.get('depth', e.get('depth_raw'))
                self.publish_setpoints(depth, e.get('heading_deg'))

            while rclpy.ok():
                t = self.now() - self.t0
                if t >= scenario['duration']:
                    break
                if route_cfg and self.nav_status.startswith(('DONE', 'ABORTED')):
                    if self.t_terminal is None:
                        self.t_terminal = t
                    if t >= self.t_terminal + record_after:
                        break
                while pending and pending[0]['at'] <= t:
                    dispatch(pending.pop(0), t)
                if self.surge_cmd is not None and t - self.last_surge_pub >= 0.1:
                    self.surge_pub.publish(Float64(data=self.surge_cmd))
                    self.last_surge_pub = t
                if dist_end is not None and t >= dist_end:
                    self.dist, dist_end = (0.0, 0.0, 0.0), None
                rclpy.spin_once(self, timeout_sec=0.02)
                still = []
                for e in conditional:
                    if e.get('when') != 'tracking_cruise':
                        raise ValueError(f'unknown event condition {e.get("when")!r}')
                    idx = self._tracking_cruise_index(e)
                    if idx is None:
                        still.append(e)
                    else:
                        dispatch(e, self.rows[idx][COLUMNS.index('t')])
                conditional = still
        finally:
            rows, self.rows = self.rows, None
            assoc, self._assoc = self._assoc, None
            arrivals = {
                'wrench': list(self.wrench_arrivals),
                'thrust': list(self.thrust_arrivals),
                'status': list(self.status_arrivals),
                'nav': list(self.nav_arrivals),
                'thrust_names': list(self.thrust_names),
            }
            self.t_done = done_transition_stamp(assoc) if assoc is not None else None
            final_status = self.status
            final_nav = self.nav_status
            final_debug = dict(zip(DEBUG_FIELDS, self.debug.data)) if self.debug else {}
            if route_cfg:
                self.stop_route()
            self.surge_cmd = None
            self.enable(False)
            self.clear_wrenches()
            self.set_params(original)
        data = np.array(rows, dtype=float).reshape(-1, len(COLUMNS))
        extra = {'path': route_path, 't_done': self.t_done, 'nav_status': final_nav,
                 'arrivals': arrivals}
        return data, fired, final_status, final_debug, self.max_alloc_mismatch, extra


def _axis_signal(col, axis, defaults):
    if axis == 'depth':
        return col['depth'], defaults['depth_band']
    if axis == 'heading':
        return np.degrees(np.unwrap(col['yaw'])), defaults['heading_band']
    if axis == 'surge':
        return col['u'], defaults.get('surge_band', 0.02)
    raise ValueError(f'unknown axis {axis}')


def _inspection_mask(col):
    return ((col['segment'] >= 0) & (col['nav_mode'] == MODE_CODES['TRACK'])
            & np.isfinite(col['segment']))


def _num(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def references_match(depth_target, heading_target, surge_target, depth, yaw, surge,
                     depth_tol, heading_tol, surge_tol=1e-3):
    """True when the controller targets are the ones this scenario should start from."""
    depth_target, heading_target, surge_target = (
        _num(depth_target), _num(heading_target), _num(surge_target))
    depth, yaw, surge = _num(depth), _num(yaw), _num(surge)
    if not all(math.isfinite(v) for v in (
            depth_target, heading_target, surge_target, depth, yaw, surge)):
        return False
    if abs(depth_target - depth) > depth_tol:
        return False
    if abs(wrap_angle(heading_target - yaw)) > heading_tol:
        return False
    return abs(surge_target - surge) <= surge_tol


def _segment_end(events, index, axis):
    """Scheduled time of the next command on this axis, or None for the last one."""
    start = events[index].get('at')
    if start is None:
        return None
    ends = []
    for j, other in enumerate(events):
        at = other.get('at')
        if j == index or at is None or at <= start:
            continue
        if axis == 'surge' and ('surge' in other or other.get('surge_silence')):
            ends.append(at)
        elif axis == 'depth' and ('depth' in other or 'depth_raw' in other):
            ends.append(at)
        elif axis == 'heading' and 'heading_deg' in other:
            ends.append(at)
    return min(ends) if ends else None


def evaluate(scenario, defaults, data, fired, final_debug, alloc_mismatch, extra=None):
    extra = extra or {}
    col = {c: data[:, i] for i, c in enumerate(COLUMNS)}
    t = col['t']
    metrics = {'allocator_mismatch': alloc_mismatch,
               'inactive_fraction': float(np.mean(col['active'] < 0.5)) if len(t) else 1.0}
    events = scenario.get('events', [])
    for ev in scenario.get('evaluate', []):
        kind = ev['type']
        axis = ev.get('axis')
        prefix = ev.get('name', axis if axis else kind)
        if kind in ('step', 'hold', 'disturbance', 'final'):
            y, band = _axis_signal(col, axis, defaults)
        if kind == 'step':
            e = events[ev['event']]
            t_step = fired.get(ev['event'])
            if t_step is None:
                m = {k: math.nan for k in (
                    'rise_time', 'overshoot_pct', 'settling_time', 'steady_state_error', 'iae',
                    'band')}
            else:
                i0 = int(np.searchsorted(t, t_step))
                y0 = y[min(i0, len(y) - 1)]
                if axis == 'depth':
                    target = e['depth']
                elif axis == 'surge':
                    target = float(e['surge'])
                else:
                    target = y0 + math.degrees(wrap_angle(math.radians(e['heading_deg'] - y0)))
                t_end = _segment_end(events, ev['event'], axis)
                m = step_metrics(t, y, t_step, y0, target, band_abs=ev.get('band_abs', band),
                                 band_rel=ev.get('band_rel', 0.02), t_end=t_end)
                sat_name = f'{axis}_saturated'
                if sat_name in col:
                    span = t >= t_step
                    if t_end is not None:
                        span = span & (t < t_end)
                    m['saturated_fraction'] = float(np.nanmean(col[sat_name][span]))
        elif kind == 'hold':
            lo, hi = ev.get('from', 0.0), ev.get('to', t[-1])
            mask = (t >= lo) & (t <= hi)
            # Depth uses the reference in effect at the start of this window, not a
            # sample left over from the previous scenario.
            if 'target' in ev:
                target = ev['target']
            elif axis == 'depth':
                target = reference_at(t, col['depth_ref'], lo)
                if not math.isfinite(target):
                    target = float(y[0])
            else:
                target = y[0]
            m = hold_metrics(t[mask], y[mask], target)
        elif kind == 'disturbance':
            m = disturbance_metrics(t, y, ev.get('target', y[0]), ev['from'], ev['to'],
                                    ev.get('band', band))
        elif kind == 'final':
            m = {'final_value': final_debug.get(ev['field'], math.nan),
                 'final_error': final_debug.get(ev['field'], math.nan) - ev['expect']}
        elif kind == 'peak':
            m = {'max_abs': float(np.nanmax(np.abs(col[ev['column']])))}
        elif kind == 'stop':
            t_cmd = fired.get(ev['event'])
            if t_cmd is None or len(t) == 0:
                m = {k: math.nan for k in (
                    'stop_time', 'stop_distance', 'max_reverse_speed', 'final_speed',
                    'speed_at_command', 'x_at_command', 'y_at_command', 'z_at_command')}
            else:
                m = stop_metrics(t, col['x'], col['y'], col['u'], t_cmd, band=ev.get('band', 0.02))
                i0 = min(int(np.searchsorted(t, t_cmd)), len(t) - 1)
                m['speed_at_command'] = float(abs(col['u'][i0]))
                m['x_at_command'] = float(col['x'][i0])
                m['y_at_command'] = float(col['y'][i0])
                m['z_at_command'] = float(col['z'][i0])
        elif kind == 'coast':
            t_cmd = fired.get(ev['event'])
            fields = ('speed_at_command', 'x_at_command', 'y_at_command', 'z_at_command',
                      'coast_distance', 'final_speed', 'speed_drop', 'max_abs_force',
                      'max_reverse_speed')
            if t_cmd is None or len(t) == 0:
                m = {k: math.nan for k in fields}
            else:
                m = coast_metrics(t, col['x'], col['y'], col['z'], col['u'], col['cmd_fx'],
                                  t_cmd)
        elif kind == 'path':
            path = extra.get('path')
            mask = _inspection_mask(col)
            if path is None or not np.any(mask):
                m = {k: math.nan for k in (
                    'cross_track_rms', 'cross_track_max', 'vertical_rms', 'vertical_max',
                    'convergence_time', 'crossover', 'time_ratio')}
            else:
                m = path_metrics(t, col['x'], col['y'], col['z'], path, t[mask][0], t[mask][-1],
                                 band=ev.get('band', 0.2))
                length = float(np.sum(np.hypot(np.diff(path[:, 0]), np.diff(path[:, 1]))))
                cruise = float(ev.get('cruise', 0.3))
                m['time_ratio'] = (t[mask][-1] - t[mask][0]) / (length / cruise)
        elif kind == 'endpoint':
            m = endpoint_metrics(t, col['x'], col['y'], col['z'], col['u'], extra.get('path'),
                                 extra.get('t_done'), drift_window=ev.get('drift_window', 10.0))
        elif kind == 'speed':
            cruise = float(ev.get('cruise', 0.3))
            mask = _inspection_mask(col) & (np.abs(col['surge_target'] - cruise) < 1e-3)
            # ignore the acceleration at each end of a cruise stretch
            if np.any(mask):
                idx = np.nonzero(mask)[0]
                keep = (t >= t[idx[0]] + ev.get('skip', 5.0)) & (t <= t[idx[-1]] - ev.get('skip', 5.0))
                mask = mask & keep
            if not np.any(mask):
                m = {'speed_error_rms': math.nan, 'speed_error_max': math.nan}
            else:
                m = speed_metrics(col['u'], cruise, mask)
        elif kind == 'turn':
            turning = col['nav_mode'] == MODE_CODES['TURN']
            m = {'max_abs_speed': float(np.max(np.abs(col['u'][turning]))) if np.any(turning)
                 else math.nan,
                 'count': float(np.sum(np.diff(turning.astype(int)) == 1))}
        elif kind == 'min_speed':
            mask = steady_tracking_mask(
                t, col['nav_mode'], col['segment'], col['u'], col['surge_target'],
                above=float(ev.get('above', 0.15)),
                band=float(ev.get('band', defaults.get('surge_band', 0.02))))
            m = {'min_speed': float(np.min(col['u'][mask])) if np.any(mask) else math.nan}
            m.update(tracking_speed_parts(
                t, col['u'], col['surge_target'], mask))
        elif kind == 'disable':
            t_cmd = fired.get(ev['event'])
            thrust = np.column_stack([col[name] for name in THRUST_COLUMNS])
            m = disable_assessment(
                t, np.column_stack([col['cmd_fx'], col['cmd_fz'], col['cmd_mz']]),
                thrust, col['active'], col['u'], t_cmd, extra.get('arrivals'))
        elif kind == 'nav_status':
            text = (extra.get('nav_status') or '').split(':', 1)[0].strip()
            m = {'mode': float(MODE_CODES.get(text, math.nan))}
        else:
            raise ValueError(f"unknown evaluation type {kind}")
        for k, v in m.items():
            metrics[f'{prefix}.{k}'] = v
    return metrics


def judge_limits(metrics, criteria):
    """criteria: {metric: limit} passes if |value| <= limit;
    {metric: [low, high]} passes if low <= value <= high."""
    results = []
    for name, limit in criteria.items():
        value = metrics.get(name, math.nan)
        if isinstance(limit, (list, tuple)):
            ok = math.isfinite(value) and limit[0] <= value <= limit[1]
        else:
            ok = math.isfinite(value) and abs(value) <= limit
        results.append((name, value, limit, ok))
    return results


def score(metrics, criteria, require_active=True):
    """Original acceptance, including the allocator and active-controller checks."""
    results = judge_limits(metrics, criteria)
    checks = [('allocator_mismatch', 1e-3)]
    if require_active:
        checks.append(('inactive_fraction', 0.0))
    for name, limit in checks:
        value = metrics[name]
        results.append((name, value, limit, value <= limit))
    return results


def main():
    argv = remove_ros_args()[1:]
    share = get_package_share_directory('rov_control')
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('scenarios', nargs='*', help="scenario names or 'all'")
    parser.add_argument('--config', default=os.path.join(share, 'config', 'test_scenarios.yaml'))
    parser.add_argument('--repeat', type=int, default=1)
    parser.add_argument('--out', default=os.path.expanduser('~/underwater_ws/log/control_tests'))
    parser.add_argument('--list', action='store_true')
    args = parser.parse_args(argv)

    with open(args.config, 'r') as f:
        cfg = yaml.safe_load(f)
    scenarios, defaults = cfg['scenarios'], cfg['defaults']
    if args.list or not args.scenarios:
        print('\n'.join(scenarios))
        return
    names = list(scenarios) if args.scenarios == ['all'] else args.scenarios
    unknown = [n for n in names if n not in scenarios]
    if unknown:
        raise SystemExit(f'unknown scenarios: {unknown}')

    os.makedirs(args.out, exist_ok=True)
    summary_path = os.path.join(args.out, 'summary.csv')
    new_file = not os.path.exists(summary_path)
    rclpy.init()
    node = ScenarioRunner()
    all_ok = True
    try:
        with open(summary_path, 'a', newline='') as sf:
            summary = csv.writer(sf)
            if new_file:
                summary.writerow(['scenario', 'run', 'metric', 'value', 'limit', 'pass'])
            for name in names:
                sc = scenarios[name]
                for k in range(args.repeat):
                    print(f'=== {name} run {k + 1}/{args.repeat}', flush=True)
                    data, fired, status, final_debug, mismatch, extra = node.run(sc, defaults)
                    csv_path = os.path.join(args.out, f'{name}_run{k + 1}.csv')
                    np.savetxt(csv_path, data, delimiter=',', header=','.join(COLUMNS),
                               comments='', fmt='%.6g')
                    metrics = evaluate(sc, defaults, data, fired, final_debug, mismatch, extra)
                    results = score(metrics, sc.get('criteria', {}),
                                    require_active=sc.get('require_active', True))
                    safety = judge_limits(metrics, sc['safety']) if sc.get('safety') else None
                    judged = results + (safety or [])
                    for metric, value in sorted(metrics.items()):
                        crit = next((r for r in judged if r[0] == metric), None)
                        if not crit:
                            limit = ''
                        elif isinstance(crit[2], (list, tuple)):
                            limit = f'in [{crit[2][0]}, {crit[2][1]}]'
                        else:
                            limit = f'<= {crit[2]}'
                        ok = ('PASS' if crit[3] else 'FAIL') if crit else ''
                        summary.writerow([name, k + 1, metric, f'{value:.6g}', limit, ok])
                        print(f'  {metric:32s} {value:12.4f}  {limit:>16s} {ok}')
                    run_ok = all(r[3] for r in results)
                    all_ok &= run_ok
                    summary.writerow([name, k + 1, 'result.acceptance',
                                      '1' if run_ok else '0', '', 'PASS' if run_ok else 'FAIL'])
                    nav = f', navigation {extra.get("nav_status")}' if sc.get('route') else ''
                    print(f'  -> acceptance {"PASS" if run_ok else "FAIL"} '
                          f'(final status {status}{nav}; {csv_path})', flush=True)
                    if safety is not None:
                        safety_ok = all(r[3] for r in safety)
                        all_ok &= safety_ok
                        summary.writerow([name, k + 1, 'result.safety',
                                          '1' if safety_ok else '0', '',
                                          'PASS' if safety_ok else 'FAIL'])
                        print(f'  -> safety assessment {"PASS" if safety_ok else "FAIL"}',
                              flush=True)
                    sf.flush()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    print('ALL PASS' if all_ok else 'SOME FAILED')
    raise SystemExit(0 if all_ok else 1)


if __name__ == '__main__':
    main()
