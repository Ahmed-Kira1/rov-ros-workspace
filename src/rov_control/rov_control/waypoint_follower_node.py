"""ROS 2 node: pipeline waypoint follower -> depth, heading and surge setpoints.

Subscribes:  /<name>/state                      nav_msgs/Odometry (see nav_state.py)
             /<name>/controller/status          std_msgs/String
Publishes:   /<name>/control/depth_setpoint     std_msgs/Float64 [m, down]
             /<name>/control/heading_setpoint   std_msgs/Float64 [rad, ENU yaw]
             /<name>/control/surge_setpoint     std_msgs/Float64 [m/s]
             /<name>/navigation/status          std_msgs/String  'MODE' or 'MODE: reason'
             /<name>/navigation/debug           std_msgs/Float64MultiArray (labels in layout)
             /<name>/navigation/path            nav_msgs/Path    ROV inspection path (latched)
             /<name>/navigation/centerline      nav_msgs/Path    pipe centerline (latched)
Services:    /<name>/navigation/start           std_srvs/Trigger
             /<name>/navigation/stop            std_srvs/Trigger

The follower never publishes a wrench: the controller stays the only owner of
/<name>/cmd_wrench and of the safety logic. The route and inspection settings
are read when start is called, so they can be changed with `ros2 param set`.
Guidance runs on state messages at `rate` (simulation time); a steady-clock
watchdog aborts on stale state, like the controller.
"""

import math
import os

import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from std_msgs.msg import Float64, Float64MultiArray, MultiArrayDimension, String
from std_srvs.srv import Trigger

from rov_control.guidance import (ABORTED, DONE, IDLE, GuidanceConfig, WaypointFollower)
from rov_control.inspection_path import (CameraMount, InspectionConfig, inspection_path,
                                         validate_path)
from rov_control.nav_state import NavState
from rov_control.route import load_route
from rov_control.wrench_budget import load_vehicle_params

ANGLE_FIELDS = ('gentle_turn', 'heading_full', 'heading_zero', 'turn_tolerance')
GUIDANCE_DEFAULTS = GuidanceConfig()
PARAMETERS = {
    'route_file': '',             # empty: the installed config/routes/classic_pipeline.yaml
    'start_mode': 'approach',     # approach | join_nearest
    'rate': 10.0,                 # [Hz sim]
    'state_timeout': 0.5,         # [s sim]
    'terminal_publish_time': 2.0,  # keep sending surge 0 this long after DONE/ABORTED [s]
    'inspection.standoff': 2.5,
    'inspection.lateral_offset': 0.0,
    'inspection.lead_in_out': True,
    'inspection.camera_mount': 'camera_mount',
    'envelope.min_depth': 0.5,
    'envelope.max_depth': 9.0,
    'envelope.geofence': 18.0,
}
for _f, _v in vars(GUIDANCE_DEFAULTS).items():
    if _f in ANGLE_FIELDS:
        PARAMETERS[f'guidance.{_f}_deg'] = math.degrees(_v)
    else:
        PARAMETERS[f'guidance.{_f}'] = _v

DEBUG_FIELDS = ('mode', 'leg', 'cross_track', 'along_track', 'remaining', 'heading_error',
                'depth_cmd', 'heading_cmd', 'surge_cmd', 'end_error')


def guidance_config(values):
    kw = {}
    for f in vars(GUIDANCE_DEFAULTS):
        if f in ANGLE_FIELDS:
            kw[f] = math.radians(float(values[f'guidance.{f}_deg']))
        else:
            kw[f] = float(values[f'guidance.{f}'])
    return GuidanceConfig(**kw)


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


class WaypointFollowerNode(Node):

    def __init__(self):
        super().__init__('waypoint_follower')
        default_veh = os.path.join(get_package_share_directory('rov_description'),
                                   'config', 'simple_rov.yaml')
        veh_file = self.declare_parameter('vehicle_params_file', default_veh).value
        for key, default in PARAMETERS.items():
            self.declare_parameter(key, default)
        self.vehicle = load_vehicle_params(veh_file)
        name = self.vehicle['name']
        self.routes_dir = os.path.join(get_package_share_directory('rov_control'),
                                       'config', 'routes')

        self.follower = None
        self.route = None
        self.nav = None
        self.controller_status = ''
        self.last_step = None
        self.terminal_since = None

        self.depth_pub = self.create_publisher(Float64, f'/{name}/control/depth_setpoint', 10)
        self.heading_pub = self.create_publisher(Float64, f'/{name}/control/heading_setpoint', 10)
        self.surge_pub = self.create_publisher(Float64, f'/{name}/control/surge_setpoint', 10)
        self.status_pub = self.create_publisher(String, f'/{name}/navigation/status', 10)
        self.debug_pub = self.create_publisher(Float64MultiArray, f'/{name}/navigation/debug', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, f'/{name}/navigation/path', latched)
        self.centerline_pub = self.create_publisher(Path, f'/{name}/navigation/centerline', latched)
        self.create_subscription(Odometry, f'/{name}/state', self.on_state, 10)
        self.create_subscription(String, f'/{name}/controller/status', self.on_status, 10)
        self.create_service(Trigger, f'/{name}/navigation/start', self.on_start)
        self.create_service(Trigger, f'/{name}/navigation/stop', self.on_stop)
        self.create_timer(0.1, self.watchdog, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.debug_layout = [MultiArrayDimension(label=','.join(DEBUG_FIELDS),
                                                 size=len(DEBUG_FIELDS), stride=len(DEBUG_FIELDS))]
        try:
            path, info = self.load_path()
            self.get_logger().info(
                f'Route {self.route.name} ({self.route.frame_id}): {len(self.route.centerline)} '
                f'centerline points -> {len(path)} path points, altitude {info["altitude"]:.2f} m '
                f'above the pipe top, camera look-ahead {info["lookahead"]:.2f} m. '
                f'Start with: ros2 service call /{name}/navigation/start std_srvs/srv/Trigger')
        except (OSError, ValueError, KeyError) as e:
            self.get_logger().error(f'Route not usable: {e}')

    # ------------------------------------------------------------------ route
    def value(self, key):
        return self.get_parameter(key).value

    def route_path(self):
        f = self.value('route_file') or 'classic_pipeline.yaml'
        if not os.path.isabs(f) and not os.path.exists(f):
            f = os.path.join(self.routes_dir, f)
        return f

    def load_path(self):
        self.route = load_route(self.route_path())
        camera = CameraMount.from_vehicle(self.vehicle, self.value('inspection.camera_mount'))
        cfg = InspectionConfig(float(self.value('inspection.standoff')),
                               float(self.value('inspection.lateral_offset')),
                               bool(self.value('inspection.lead_in_out')))
        path, info = inspection_path(self.route, camera, cfg)
        g = guidance_config({k: self.value(k) for k in PARAMETERS})
        validate_path(path, g.surface_z, float(self.value('envelope.min_depth')),
                      float(self.value('envelope.max_depth')),
                      float(self.value('envelope.geofence')))
        self.publish_paths(path)
        return path, info

    def publish_paths(self, path):
        stamp = self.get_clock().now().to_msg()
        for pub, points in ((self.path_pub, path), (self.centerline_pub, self.route.centerline)):
            msg = Path()
            msg.header.frame_id = self.route.frame_id
            msg.header.stamp = stamp
            for p in points:
                pose = PoseStamped()
                pose.header = msg.header
                pose.pose.position.x, pose.pose.position.y, pose.pose.position.z = (
                    float(v) for v in p)
                pose.pose.orientation.w = 1.0
                msg.poses.append(pose)
            pub.publish(msg)

    # --------------------------------------------------------------- services
    def on_start(self, request, response):
        response.success = False
        if self.follower is not None and self.follower.mode not in (IDLE, DONE, ABORTED):
            response.message = f'already running ({self.follower.status}); stop first'
            return response
        if self.nav is None:
            response.message = 'no state received yet'
            return response
        if not self.controller_status.startswith('ACTIVE'):
            response.message = f'controller is not ACTIVE ({self.controller_status or "unknown"})'
            return response
        try:
            path, _ = self.load_path()
            if self.nav.frame_id != self.route.frame_id:
                raise ValueError(f'state frame {self.nav.frame_id!r} differs from the route '
                                 f'frame {self.route.frame_id!r}')
            follower = WaypointFollower(path, guidance_config({k: self.value(k)
                                                               for k in PARAMETERS}))
            follower.start(self.nav, self.value('start_mode'))
        except (OSError, ValueError, KeyError) as e:
            response.message = f'start rejected: {e}'
            self.get_logger().warn(response.message)
            return response
        self.follower = follower
        self.last_step = None
        self.terminal_since = None
        response.success = True
        response.message = (f'following {self.route.name}: {len(follower.legs)} legs, '
                            f'start mode {self.value("start_mode")}')
        self.get_logger().info(response.message.capitalize())
        return response

    def on_stop(self, request, response):
        if self.follower is None or self.follower.mode in (IDLE, DONE, ABORTED):
            response.success, response.message = True, 'not running'
            return response
        self.follower.stop('stop requested')
        self.get_logger().warn('Stop requested: speed 0, holding depth and heading')
        response.success, response.message = True, 'stopping'
        return response

    # ----------------------------------------------------------------- inputs
    def on_status(self, msg):
        self.controller_status = msg.data

    def on_state(self, msg):
        nav = NavState.from_odometry(msg)
        if not nav.is_finite():
            self.abort('state is not finite')
            return
        self.nav = nav
        if self.follower is None:
            return
        if self.last_step is not None and 0.0 <= nav.stamp - self.last_step < \
                1.0 / float(self.value('rate')) - 1e-6:
            return
        self.last_step = nav.stamp
        self.step(nav)

    def abort(self, reason):
        if self.follower is not None and self.follower.mode not in (IDLE, DONE, ABORTED):
            self.follower.abort(reason)
            self.get_logger().error(f'ABORTED: {reason}. Speed 0 sent.')
            self.publish_surge(0.0)

    def step(self, nav):
        f = self.follower
        if f.mode not in (IDLE, DONE, ABORTED):
            if nav.frame_id != self.route.frame_id:
                self.abort(f'state frame {nav.frame_id!r} is not {self.route.frame_id!r}')
            elif not self.controller_status.startswith('ACTIVE'):
                self.abort(f'controller not ACTIVE ({self.controller_status})')
        before = f.mode
        out = f.update(nav)
        if f.mode != before:
            self.get_logger().info(f'Navigation {before} -> {f.status}')
        if f.mode in (DONE, ABORTED):
            if self.terminal_since is None:
                self.terminal_since = nav.stamp
            if nav.stamp - self.terminal_since > float(self.value('terminal_publish_time')):
                out = dict(out, depth=None, heading=None, surge=None)
        if out.get('depth') is not None:
            self.depth_pub.publish(Float64(data=float(out['depth'])))
        if out.get('heading') is not None:
            self.heading_pub.publish(Float64(data=float(out['heading'])))
        if out.get('surge') is not None:
            self.publish_surge(out['surge'])
        values = dict(out, depth_cmd=out.get('depth'), heading_cmd=out.get('heading'),
                      surge_cmd=out.get('surge'))
        debug = Float64MultiArray(data=[math.nan if values.get(k) is None else float(values[k])
                                        for k in DEBUG_FIELDS])
        debug.layout.dim = self.debug_layout
        self.debug_pub.publish(debug)
        self.status_pub.publish(String(data=f.status))

    def publish_surge(self, speed):
        self.surge_pub.publish(Float64(data=float(speed)))

    # --------------------------------------------------------------- watchdog
    def watchdog(self):
        f = self.follower
        if f is not None and f.mode not in (IDLE, DONE, ABORTED) and self.nav is not None:
            now = self.get_clock().now().nanoseconds * 1e-9
            age = now - self.nav.stamp
            if age > float(self.value('state_timeout')):
                self.abort(f'state is {age:.2f} s old')
        self.status_pub.publish(String(data=f.status if f is not None else IDLE))

    def shutdown(self):
        if self.follower is not None and self.follower.mode not in (IDLE, DONE, ABORTED):
            self.publish_surge(0.0)
            self.get_logger().info('Shutting down: speed 0 sent')


def main():
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = WaypointFollowerNode()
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
