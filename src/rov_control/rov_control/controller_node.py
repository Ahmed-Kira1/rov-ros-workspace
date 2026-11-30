"""ROS 2 node: depth, heading and surge-speed control -> body wrench for the thrust allocator.

Subscribes:  /<name>/state                         nav_msgs/Odometry (pose world, twist body)
             /<name>/control/depth_setpoint        std_msgs/Float64  [m, positive down]
             /<name>/control/heading_setpoint      std_msgs/Float64  [rad, ENU yaw]
             /<name>/control/surge_setpoint        std_msgs/Float64  [m/s, body forward]
Publishes:   /<name>/cmd_wrench                    geometry_msgs/Wrench (body FLU) while ACTIVE
             /<name>/controller/status             std_msgs/String  'MODE' or 'MODE: reason'
             /<name>/controller/debug              std_msgs/Float64MultiArray (labels in layout)
Services:    /<name>/controller/enable             std_srvs/SetBool

The control step runs once per state message and takes dt from the message
stamps (simulation time), so it does not depend on how often /clock is
published. A watchdog compares the newest state stamp with the simulation
clock and faults if the state is stale.
Setpoints are only accepted while ACTIVE; enabling holds the current depth and
heading and ramps the speed to zero. The surge loop is off unless surge.enabled
is true. A speed setpoint must be refreshed within surge.setpoint_timeout
(simulation time), otherwise the speed target returns to zero, so a guidance
node that stops publishing cannot leave the vehicle driving.
Parameters can be changed at runtime with `ros2 param set`.
"""

import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Wrench
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension, String
from std_srvs.srv import SetBool

from rov_control.depth_heading import (DEBUG_FIELDS, AxisGains, ControllerConfig,
                                       DepthHeadingController, State, SurgeGains)
from rov_control.supervisor import ACTIVE, FAULT, IDLE, WAITING, Supervisor
from rov_control.wrench_budget import WrenchLimits, check_limits, load_vehicle_params

DEFAULTS = ControllerConfig()

PARAMETERS = {
    'state_timeout': 0.25,
    'watchdog_rate': 20.0,
    'autostart': False,
    'surface_z': DEFAULTS.surface_z,
    'min_depth': DEFAULTS.min_depth,
    'max_depth': DEFAULTS.max_depth,
    'depth_fault_margin': 0.5,
    'max_tilt': 0.5,
    'net_buoyancy': DEFAULTS.net_buoyancy,
    'min_tilt_cos': DEFAULTS.min_tilt_cos,
    'anti_windup': DEFAULTS.anti_windup,
    'max_dt': DEFAULTS.max_dt,
    'limits.force_x': 20.0,
    'limits.force_z': DEFAULTS.force_z_limit,
    'limits.torque_z': DEFAULTS.torque_z_limit,
}
for _axis in ('depth', 'heading'):
    _g = getattr(DEFAULTS, _axis)
    PARAMETERS.update({
        f'{_axis}.enabled': _g.enabled,
        f'{_axis}.kp': _g.kp,
        f'{_axis}.ki': _g.ki,
        f'{_axis}.kd': _g.kd,
        f'{_axis}.integral_limit': _g.integral_limit,
        f'{_axis}.setpoint_rate': _g.setpoint_rate,
    })
PARAMETERS.update({
    'surge.enabled': DEFAULTS.surge.enabled,
    'surge.kp': DEFAULTS.surge.kp,
    'surge.ki': DEFAULTS.surge.ki,
    'surge.integral_limit': DEFAULTS.surge.integral_limit,
    'surge.accel_limit': DEFAULTS.surge.accel_limit,
    'surge.max_speed': DEFAULTS.surge.max_speed,
    'surge.max_reverse': DEFAULTS.surge.max_reverse,
    'surge.setpoint_timeout': 0.5,
    # Feedforward model; the defaults are replaced by the vehicle YAML values
    # (total mass, -xU, -xUabsU) unless set in the parameter file.
    'surge.mass': DEFAULTS.surge.mass,
    'surge.drag_linear': DEFAULTS.surge.drag_linear,
    'surge.drag_quadratic': DEFAULTS.surge.drag_quadratic,
})
SURGE_KEYS = ('kp', 'ki', 'integral_limit', 'accel_limit', 'max_speed', 'max_reverse',
              'mass', 'drag_linear', 'drag_quadratic')


def surge_defaults_from_vehicle(vehicle):
    body = vehicle['body']
    mass = body['mass'] + vehicle['propeller']['mass'] * len(vehicle['thrusters'])
    return {'surge.mass': mass, 'surge.drag_linear': -body['damping']['xU'],
            'surge.drag_quadratic': -body['damping']['xUabsU']}


def config_from(values):
    def axis(name):
        return AxisGains(
            kp=float(values[f'{name}.kp']), ki=float(values[f'{name}.ki']),
            kd=float(values[f'{name}.kd']),
            integral_limit=float(values[f'{name}.integral_limit']),
            setpoint_rate=float(values[f'{name}.setpoint_rate']),
            enabled=bool(values[f'{name}.enabled']))
    surge = SurgeGains(enabled=bool(values['surge.enabled']),
                       **{k: float(values[f'surge.{k}']) for k in SURGE_KEYS})
    return ControllerConfig(
        depth=axis('depth'), heading=axis('heading'), surge=surge,
        force_x_limit=float(values['limits.force_x']),
        force_z_limit=float(values['limits.force_z']),
        torque_z_limit=float(values['limits.torque_z']),
        surface_z=float(values['surface_z']),
        min_depth=float(values['min_depth']), max_depth=float(values['max_depth']),
        net_buoyancy=float(values['net_buoyancy']),
        min_tilt_cos=float(values['min_tilt_cos']),
        anti_windup=bool(values['anti_windup']),
        max_dt=float(values['max_dt']))


def limits_from(values):
    return WrenchLimits(float(values['limits.force_x']), float(values['limits.force_z']),
                        float(values['limits.torque_z']))


def stamp_seconds(stamp):
    return Time.from_msg(stamp).nanoseconds * 1e-9


class DepthHeadingControllerNode(Node):

    def __init__(self):
        super().__init__('depth_heading_controller')
        default_veh = os.path.join(get_package_share_directory('rov_description'),
                                   'config', 'simple_rov.yaml')
        veh_file = self.declare_parameter('vehicle_params_file', default_veh).value
        self.vehicle = load_vehicle_params(veh_file)
        name = self.vehicle['name']
        defaults = dict(PARAMETERS, **surge_defaults_from_vehicle(self.vehicle))
        for key, default in defaults.items():
            self.declare_parameter(key, default)
        self.values = {k: self.get_parameter(k).value for k in PARAMETERS}
        check_limits(self.vehicle, limits_from(self.values))

        self.controller = DepthHeadingController(config_from(self.values))
        self.supervisor = Supervisor(state_timeout=self.values['state_timeout'])
        self.latest_state = None
        self.latest_stamp = None
        self.last_control_stamp = None
        self.autostart_done = False
        self.last_surge_time = None
        self.logged = {}

        self.cmd_pub = self.create_publisher(Wrench, f'/{name}/cmd_wrench', 10)
        self.status_pub = self.create_publisher(String, f'/{name}/controller/status', 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, f'/{name}/controller/debug', 10)
        self.create_subscription(Odometry, f'/{name}/state', self.on_state, 10)
        self.create_subscription(Float64, f'/{name}/control/depth_setpoint', self.on_depth, 10)
        self.create_subscription(Float64, f'/{name}/control/heading_setpoint', self.on_heading, 10)
        self.create_subscription(Float64, f'/{name}/control/surge_setpoint', self.on_surge, 10)
        self.create_service(SetBool, f'/{name}/controller/enable', self.on_enable)
        # Steady-clock timer so the mode is reported even before /clock exists.
        # Ages are still measured in simulation time, so a paused simulation
        # does not make the state look stale.
        self.create_timer(1.0 / self.values['watchdog_rate'], self.watchdog,
                          clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.add_on_set_parameters_callback(self.on_parameters)

        self.debug_layout = [MultiArrayDimension(label=','.join(DEBUG_FIELDS),
                                                 size=len(DEBUG_FIELDS), stride=len(DEBUG_FIELDS))]
        c = self.controller.config
        self.get_logger().info(
            f'Depth: kp={c.depth.kp} ki={c.depth.ki} kd={c.depth.kd} |Fz|<={c.force_z_limit} N; '
            f'heading: kp={c.heading.kp} ki={c.heading.ki} kd={c.heading.kd} '
            f'|Mz|<={c.torque_z_limit} N m; surge: '
            + (f'kp={c.surge.kp} ki={c.surge.ki} |Fx|<={c.force_x_limit} N, '
               f'speed in [-{c.surge.max_reverse}, {c.surge.max_speed}] m/s, '
               f'feedforward M={c.surge.mass:.1f} D={c.surge.drag_linear} '
               f'D2={c.surge.drag_quadratic}' if c.surge.enabled else 'off (Fx = 0)')
            + f'. Waiting for clock, /{name}/state and the allocator; '
            f'enable with: ros2 service call /{name}/controller/enable std_srvs/srv/SetBool '
            '"{data: true}"')

    # ---------------------------------------------------------------- outputs
    def publish_wrench(self, w):
        msg = Wrench()
        (msg.force.x, msg.force.y, msg.force.z,
         msg.torque.x, msg.torque.y, msg.torque.z) = (float(v) for v in w)
        self.cmd_pub.publish(msg)

    def publish_zero(self):
        self.publish_wrench([0.0] * 6)

    def enter_fault(self, reason):
        if self.supervisor.fault(reason):
            self.publish_zero()
            self.get_logger().error(f'FAULT: {reason}. Zero wrench sent; '
                                    'disable (enable false) to clear.')

    # ---------------------------------------------------------------- inputs
    def on_state(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        lin, ang = msg.twist.twist.linear, msg.twist.twist.angular
        stamp = stamp_seconds(msg.header.stamp)
        try:
            state = State.from_odometry((p.x, p.y, p.z), (q.x, q.y, q.z, q.w),
                                        (lin.x, lin.y, lin.z), (ang.x, ang.y, ang.z))
        except (ValueError, ZeroDivisionError):
            state = None
        if state is None or not state.is_finite():
            self.enter_fault('state is not finite')
            return
        self.latest_state, self.latest_stamp = state, stamp

        if self.supervisor.mode != ACTIVE:
            self.last_control_stamp = None
            return
        v = self.values
        depth = self.controller.depth_of(state.z)
        if max(abs(state.roll), abs(state.pitch)) > v['max_tilt']:
            self.enter_fault(f'tilt above {v["max_tilt"]} rad')
            return
        if depth < 0.0 or depth > v['max_depth'] + v['depth_fault_margin']:
            self.enter_fault(f'depth {depth:.2f} m outside the safe envelope')
            return

        self.check_surge_timeout()
        if self.last_control_stamp is None:
            dt = 0.0
        else:
            dt = stamp - self.last_control_stamp
            if dt < 0.0:
                self.enter_fault('state time went backwards')
                return
            if dt == 0.0:
                return
        self.last_control_stamp = stamp
        wrench, diag = self.controller.update(state, dt)
        self.publish_wrench(wrench)
        debug = Float64MultiArray(data=[float(diag[k]) for k in DEBUG_FIELDS])
        debug.layout.dim = self.debug_layout
        self.debug_pub.publish(debug)

    def log_setpoint(self, key, value, tolerance, text):
        """Info log only when the setpoint changed noticeably: a guidance node
        streams setpoints at 10 Hz."""
        last = self.logged.get(key)
        if last is None or abs(value - last) > tolerance:
            self.logged[key] = value
            self.get_logger().info(text)

    def on_depth(self, msg):
        if self.supervisor.mode != ACTIVE:
            self.get_logger().warn('Depth setpoint ignored: controller not ACTIVE',
                                   throttle_duration_sec=2.0)
            return
        try:
            used = self.controller.set_depth_target(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'Depth setpoint rejected: {e}')
            return
        if used != msg.data:
            self.get_logger().warn(f'Depth setpoint {msg.data:.2f} m clamped to {used:.2f} m',
                                   throttle_duration_sec=2.0)
        self.log_setpoint('depth', used, 0.05, f'Depth setpoint {used:.2f} m')

    def on_heading(self, msg):
        if self.supervisor.mode != ACTIVE:
            self.get_logger().warn('Heading setpoint ignored: controller not ACTIVE',
                                   throttle_duration_sec=2.0)
            return
        try:
            used = self.controller.set_heading_target(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'Heading setpoint rejected: {e}')
            return
        self.log_setpoint('heading', used, math.radians(5.0),
                          f'Heading setpoint {used:.3f} rad ({math.degrees(used):.1f} deg)')

    def on_surge(self, msg):
        if self.supervisor.mode != ACTIVE:
            self.get_logger().warn('Surge setpoint ignored: controller not ACTIVE',
                                   throttle_duration_sec=2.0)
            return
        if not self.values['surge.enabled']:
            self.get_logger().warn('Surge setpoint ignored: surge.enabled is false',
                                   throttle_duration_sec=5.0)
            return
        try:
            used = self.controller.set_surge_target(msg.data)
        except ValueError as e:
            self.get_logger().warn(f'Surge setpoint rejected: {e}')
            return
        self.last_surge_time = self.get_clock().now().nanoseconds * 1e-9
        if used != msg.data:
            self.get_logger().warn(f'Surge setpoint {msg.data:.2f} m/s clamped to {used:.2f} m/s',
                                   throttle_duration_sec=2.0)
        self.log_setpoint('surge', used, 0.05, f'Surge setpoint {used:.2f} m/s')

    def check_surge_timeout(self):
        if self.last_surge_time is None or self.controller.surge_ref.target == 0.0:
            return
        now = self.get_clock().now().nanoseconds * 1e-9
        age = now - self.last_surge_time
        if age > self.values['surge.setpoint_timeout'] or age < 0.0:
            self.controller.set_surge_target(0.0)
            self.last_surge_time = None
            self.logged.pop('surge', None)
            self.get_logger().warn(f'No surge setpoint for {age:.2f} s: speed target set to 0')

    def on_enable(self, request, response):
        if request.data:
            was_active = self.supervisor.mode == ACTIVE
            ok, message = self.supervisor.request_enable()
            if ok and not was_active:
                self.controller.reset(self.latest_state)
                self.last_control_stamp = None
                self.last_surge_time = None
                self.logged.clear()
                c = self.controller
                message = (f'enabled, holding depth {c.depth_ref.target:.2f} m, '
                           f'heading {c.heading_ref.target:.3f} rad'
                           + (', speed 0 m/s' if self.values['surge.enabled'] else ''))
                self.get_logger().info(message.capitalize())
        else:
            if self.supervisor.request_disable():
                self.publish_zero()
            ok, message = True, 'disabled'
            self.get_logger().info('Disabled')
        response.success, response.message = ok, message
        return response

    def on_parameters(self, params):
        values = dict(self.values)
        for p in params:
            if p.name in values:
                values[p.name] = p.value
        try:
            if values['limits.force_x'] != self.values['limits.force_x'] or \
               values['limits.force_z'] != self.values['limits.force_z'] or \
               values['limits.torque_z'] != self.values['limits.torque_z']:
                check_limits(self.vehicle, limits_from(values))
            self.controller.configure(config_from(values))
        except (ValueError, TypeError) as e:
            return SetParametersResult(successful=False, reason=str(e))
        self.values = values
        self.supervisor.state_timeout = float(values['state_timeout'])
        return SetParametersResult(successful=True)

    # --------------------------------------------------------------- watchdog
    def watchdog(self):
        now = self.get_clock().now().nanoseconds * 1e-9
        connected = self.cmd_pub.get_subscription_count() > 0
        before = self.supervisor.mode
        if self.supervisor.update(now, self.latest_stamp, connected):
            self.publish_zero()
            self.get_logger().error(f'FAULT: {self.supervisor.reason}. Zero wrench sent; '
                                    'disable (enable false) to clear.')
        elif before != self.supervisor.mode:
            reason = f' ({self.supervisor.reason})' if self.supervisor.reason else ''
            self.get_logger().info(f'Mode {before} -> {self.supervisor.mode}{reason}')

        if self.values['autostart'] and not self.autostart_done and self.supervisor.mode == IDLE:
            self.autostart_done = True
            self.on_enable(SetBool.Request(data=True), SetBool.Response())

        mode, reason = self.supervisor.mode, self.supervisor.reason
        text = f'{mode}: {reason}' if reason and mode in (FAULT, WAITING) else mode
        self.status_pub.publish(String(data=text))

    def shutdown(self):
        if self.supervisor.mode == ACTIVE:
            self.publish_zero()
            self.get_logger().info('Shutting down: zero wrench sent')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = DepthHeadingControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.shutdown()
        finally:
            node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()


if __name__ == '__main__':
    main()
