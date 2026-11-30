"""Depth, heading and surge-speed control law (no ROS).

Three independent loops, each on one degree of freedom:

  depth:   e_z = z_ref - z,            F_z^w = PID(e_z, dz_ref/dt - dz/dt) - net_buoyancy
           force.z = clamp(F_z^w / max(cos(roll) cos(pitch), min_tilt_cos), force_z_limit)
  heading: e_psi = wrap(psi_ref - psi), torque.z = PID(e_psi, dpsi_ref/dt - dpsi/dt)
  surge:   e_u = u_ref - u,
           force.x = clamp(M du_ref/dt + D u_ref + D2 u_ref |u_ref| + PI(e_u), force_x_limit)

The depth loop works on world z (up) to avoid sign errors; depth only appears at
the interface (d = surface_z - z). The surge loop uses the body forward speed u
and a drag-model feedforward; it is off by default (surge.enabled false), and
then force.x is exactly 0. Sway, roll and pitch are never commanded: sway and
roll cannot be produced by this thruster layout and pitch is passively stable.
"""

import math
from dataclasses import dataclass, field

import numpy as np

from rov_control.geometry import quat_to_rpy, tilt_compensation, vertical_rate, wrap_angle, yaw_rate
from rov_control.pid import PID, clamp
from rov_control.reference import RateLimitedSetpoint


@dataclass
class State:
    z: float          # world, up [m]
    roll: float       # [rad]
    pitch: float
    yaw: float
    z_rate: float     # world vertical velocity [m/s]
    yaw_rate: float   # Euler yaw rate [rad/s]
    surge_speed: float = 0.0   # body forward velocity u [m/s]

    @classmethod
    def from_odometry(cls, position, quaternion, v_body, w_body):
        """position (x, y, z) world; quaternion (x, y, z, w); twist in the body frame."""
        roll, pitch, yaw = quat_to_rpy(*quaternion)
        return cls(
            z=float(position[2]), roll=roll, pitch=pitch, yaw=yaw,
            z_rate=vertical_rate(roll, pitch, *v_body),
            yaw_rate=yaw_rate(roll, pitch, w_body[1], w_body[2]),
            surge_speed=float(v_body[0]),
        )

    def is_finite(self):
        return all(math.isfinite(v) for v in (self.z, self.roll, self.pitch, self.yaw,
                                              self.z_rate, self.yaw_rate, self.surge_speed))


@dataclass
class AxisGains:
    kp: float
    ki: float
    kd: float
    integral_limit: float
    setpoint_rate: float = 0.0   # prefilter rate limit, 0 disables it
    enabled: bool = True


@dataclass
class SurgeGains:
    kp: float = 24.0              # [N/(m/s)]
    ki: float = 12.0              # [N/m]
    integral_limit: float = 5.0   # [N]
    accel_limit: float = 0.1      # reference prefilter [m/s^2], 0 disables it
    max_speed: float = 0.5        # setpoints clamped to [-max_reverse, max_speed] [m/s]
    max_reverse: float = 0.1
    mass: float = 23.8            # feedforward model: M du/dt + D u + D2 u|u| [kg]
    drag_linear: float = 5.0      # D [N s/m], positive
    drag_quadratic: float = 31.5  # D2 [N s^2/m^2], positive
    enabled: bool = False


@dataclass
class ControllerConfig:
    depth: AxisGains = field(default_factory=lambda: AxisGains(24.0, 2.4, 43.0, 10.0, 0.25))
    heading: AxisGains = field(default_factory=lambda: AxisGains(1.1, 0.17, 1.0, 0.5, 0.3))
    surge: SurgeGains = field(default_factory=SurgeGains)
    force_x_limit: float = 20.0
    force_z_limit: float = 40.0
    torque_z_limit: float = 3.0
    surface_z: float = 0.0
    min_depth: float = 0.5
    max_depth: float = 9.0
    net_buoyancy: float = 0.0     # [N], buoyancy minus weight; the feedforward cancels it
    min_tilt_cos: float = 0.7
    anti_windup: bool = True
    max_dt: float = 0.2           # longer gaps skip integration


class DepthHeadingController:

    def __init__(self, config=None):
        self.config = config or ControllerConfig()
        c = self.config
        self.depth_pid = PID(c.depth.kp, c.depth.ki, c.depth.kd, c.force_z_limit,
                             c.depth.integral_limit, c.anti_windup)
        self.heading_pid = PID(c.heading.kp, c.heading.ki, c.heading.kd, c.torque_z_limit,
                               c.heading.integral_limit, c.anti_windup)
        self.surge_pid = PID(c.surge.kp, c.surge.ki, 0.0, c.force_x_limit,
                             c.surge.integral_limit, c.anti_windup)
        self.depth_ref = RateLimitedSetpoint(c.depth.setpoint_rate)
        self.heading_ref = RateLimitedSetpoint(c.heading.setpoint_rate, angular=True)
        self.surge_ref = RateLimitedSetpoint(c.surge.accel_limit)
        self.surge_ff = 0.0

    def configure(self, config):
        """Apply new gains and limits without resetting the loop state."""
        if config.min_depth >= config.max_depth:
            raise ValueError('min_depth must be smaller than max_depth')
        s = config.surge
        if s.max_speed < 0.0 or s.max_reverse < 0.0 or s.accel_limit < 0.0:
            raise ValueError('surge speed and acceleration limits must not be negative')
        if s.mass < 0.0 or s.drag_linear < 0.0 or s.drag_quadratic < 0.0:
            raise ValueError('surge feedforward coefficients must not be negative')
        surge_gains = AxisGains(s.kp, s.ki, 0.0, s.integral_limit)
        for pid, gains, limit in ((self.depth_pid, config.depth, config.force_z_limit),
                                  (self.heading_pid, config.heading, config.torque_z_limit),
                                  (self.surge_pid, surge_gains, config.force_x_limit)):
            if limit <= 0.0 or gains.integral_limit < 0.0:
                raise ValueError('limits must be positive')
            pid.kp, pid.ki, pid.kd = gains.kp, gains.ki, gains.kd
            pid.output_limit = limit
            pid.integral_limit = gains.integral_limit
            pid.anti_windup = config.anti_windup
        self.depth_ref.max_rate = config.depth.setpoint_rate
        self.heading_ref.max_rate = config.heading.setpoint_rate
        self.surge_ref.max_rate = s.accel_limit
        self.config = config
        self.surge_ref.set_target(self.clamp_speed(self.surge_ref.target))

    def depth_of(self, z):
        return self.config.surface_z - z

    def reset(self, state):
        """Bumpless start: hold the current depth and heading."""
        depth = min(max(self.depth_of(state.z), self.config.min_depth), self.config.max_depth)
        self.depth_ref.reset(self.depth_of(state.z))
        self.depth_ref.set_target(depth)
        self.heading_ref.reset(state.yaw)
        self.surge_ref.reset(self.clamp_speed(state.surge_speed))
        self.surge_ref.set_target(0.0)
        self.depth_pid.reset()
        self.heading_pid.reset()
        self.surge_pid.reset()

    def clamp_speed(self, speed):
        s = self.config.surge
        return min(max(float(speed), -s.max_reverse), s.max_speed)

    def set_depth_target(self, depth):
        if not math.isfinite(depth):
            raise ValueError('depth setpoint is not finite')
        clamped = min(max(float(depth), self.config.min_depth), self.config.max_depth)
        self.depth_ref.set_target(clamped)
        return clamped

    def set_heading_target(self, heading):
        if not math.isfinite(heading):
            raise ValueError('heading setpoint is not finite')
        self.heading_ref.set_target(heading)
        return self.heading_ref.target

    def set_surge_target(self, speed):
        """Body forward speed setpoint [m/s]; returns the clamped value used."""
        if not math.isfinite(speed):
            raise ValueError('surge setpoint is not finite')
        clamped = self.clamp_speed(speed)
        self.surge_ref.set_target(clamped)
        return clamped

    def update(self, state, dt):
        """One control step. Returns the body wrench [Fx, Fy, Fz, Mx, My, Mz] and diagnostics."""
        if not state.is_finite():
            raise ValueError('state is not finite')
        c = self.config
        dt_int = dt if 0.0 < dt <= c.max_dt else 0.0

        d_ref = self.depth_ref.update(dt_int)
        z_ref = c.surface_z - d_ref
        z_ref_rate = -self.depth_ref.rate
        if c.depth.enabled:
            e_z = z_ref - state.z
            f_world = self.depth_pid.update(e_z, z_ref_rate - state.z_rate, dt_int,
                                            feedforward=-c.net_buoyancy)
            f_body = clamp(tilt_compensation(f_world, state.roll, state.pitch, c.min_tilt_cos),
                           c.force_z_limit)
        else:
            self.depth_pid.reset()
            f_world = f_body = 0.0

        psi_ref = self.heading_ref.update(dt_int)
        e_psi = wrap_angle(psi_ref - state.yaw)
        if c.heading.enabled:
            m_z = self.heading_pid.update(e_psi, self.heading_ref.rate - state.yaw_rate, dt_int)
        else:
            self.heading_pid.reset()
            m_z = 0.0

        s = c.surge
        u_ref = self.surge_ref.update(dt_int)
        e_u = u_ref - state.surge_speed
        if s.enabled:
            self.surge_ff = (s.mass * self.surge_ref.rate + s.drag_linear * u_ref
                             + s.drag_quadratic * u_ref * abs(u_ref))
            f_x = self.surge_pid.update(e_u, 0.0, dt_int, feedforward=self.surge_ff)
        else:
            self.surge_pid.reset()
            self.surge_ff = f_x = 0.0

        wrench = np.array([f_x, 0.0, f_body, 0.0, 0.0, m_z])
        diag = {
            'depth_target': self.depth_ref.target,
            'depth_ref': d_ref,
            'depth': self.depth_of(state.z),
            'depth_error': d_ref - self.depth_of(state.z),
            'force_z_world': f_world,
            'force_z': f_body,
            'depth_p': self.depth_pid.p,
            'depth_i': self.depth_pid.integral,
            'depth_d': self.depth_pid.d,
            'depth_saturated': float(self.depth_pid.saturated or abs(f_body) >= c.force_z_limit),
            'heading_target': self.heading_ref.target,
            'heading_ref': psi_ref,
            'heading': state.yaw,
            'heading_error': e_psi,
            'torque_z': m_z,
            'heading_p': self.heading_pid.p,
            'heading_i': self.heading_pid.integral,
            'heading_d': self.heading_pid.d,
            'heading_saturated': float(self.heading_pid.saturated),
            'dt': dt,
            'surge_target': self.surge_ref.target,
            'surge_ref': u_ref,
            'surge_speed': state.surge_speed,
            'surge_error': e_u,
            'force_x': f_x,
            'surge_ff': self.surge_ff,
            'surge_p': self.surge_pid.p,
            'surge_i': self.surge_pid.integral,
            'surge_saturated': float(self.surge_pid.saturated),
        }
        return wrench, diag


DEBUG_FIELDS = (
    'depth_target', 'depth_ref', 'depth', 'depth_error', 'force_z_world', 'force_z',
    'depth_p', 'depth_i', 'depth_d', 'depth_saturated',
    'heading_target', 'heading_ref', 'heading', 'heading_error', 'torque_z',
    'heading_p', 'heading_i', 'heading_d', 'heading_saturated', 'dt',
    'surge_target', 'surge_ref', 'surge_speed', 'surge_error', 'force_x', 'surge_ff',
    'surge_p', 'surge_i', 'surge_saturated',
)
