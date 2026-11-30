"""Simple vehicle models for model-in-the-loop checks (no ROS).

simulate(): decoupled 1-DOF heave and yaw
    M  dw/dt = force_z + zW w + zWabsW w|w| + net_buoyancy + disturbance_z
    Iz dr/dt = torque_z + nR r + nRabsR r|r| + disturbance_mz

simulate_planar(): adds surge and the horizontal kinematics (sway taken as 0,
which holds on Gazebo Classic: no added mass, so no Munk moment or sway coupling)
    Mx du/dt = force_x + xU u + xUabsU u|u| + disturbance_x (body)
    dx/dt = u cos(yaw),  dy/dt = u sin(yaw),  dz/dt = w,  dyaw/dt = r

Parameters come from the vehicle YAML (damping coefficients are negative).
Gazebo Classic does not apply added mass, so it is off by default; the Harmonic
model adds body.added_mass. Roll and pitch are taken as zero.
"""

import math
from dataclasses import dataclass

import numpy as np

from rov_control.depth_heading import State
from rov_control.nav_state import NavState


@dataclass
class PlantParams:
    mass: float
    izz: float
    heave_lin: float
    heave_quad: float
    yaw_lin: float
    yaw_quad: float
    net_buoyancy: float = 0.0
    surge_mass: float = 0.0
    surge_lin: float = 0.0
    surge_quad: float = 0.0

    @classmethod
    def from_vehicle(cls, params, added_mass=False, net_buoyancy=0.0):
        body, prop = params['body'], params['propeller']
        L, W, _ = body['size']
        mass = body['mass'] + prop['mass'] * len(params['thrusters'])
        surge_mass = mass
        izz = body['mass'] * (L * L + W * W) / 12.0
        for t in params['thrusters']:
            x, y, _ = t['position']
            izz += prop['mass'] * (0.5 * prop['radius'] ** 2 + x * x + y * y)
        if added_mass:
            surge_mass += body['added_mass']['xx']
            mass += body['added_mass']['zz']
            izz += body['added_mass']['rr']
        d = body['damping']
        return cls(mass, izz, d['zW'], d['zWabsW'], d['nR'], d['nRabsR'], net_buoyancy,
                   surge_mass, d['xU'], d['xUabsU'])


def simulate(controller, plant, duration, z0=-8.0, yaw0=0.0, control_period=0.02,
             physics_dt=0.001, setpoints=(), disturbance=None):
    """Run the controller against the plant.

    setpoints: list of (time, depth or None, heading or None) applied once.
    disturbance: function t -> (force_z, torque_z) in the world frame.
    Returns a dict of numpy arrays sampled at the control period.
    """
    z, w, yaw, r = z0, 0.0, yaw0, 0.0
    controller.reset(State(z, 0.0, 0.0, yaw, w, r))
    pending = sorted(setpoints, key=lambda s: s[0])
    log = {k: [] for k in ('t', 'z', 'depth', 'yaw', 'force_z', 'torque_z',
                           'depth_ref', 'heading_ref')}
    steps_per_control = int(round(control_period / physics_dt))
    n_control = int(round(duration / control_period))
    wrench = np.zeros(6)
    for k in range(n_control + 1):
        t = k * control_period
        while pending and pending[0][0] <= t + 1e-9:
            _, depth, heading = pending.pop(0)
            if depth is not None:
                controller.set_depth_target(depth)
            if heading is not None:
                controller.set_heading_target(heading)
        wrench, diag = controller.update(State(z, 0.0, 0.0, yaw, w, r), control_period)
        for key, val in (('t', t), ('z', z), ('depth', -z), ('yaw', yaw),
                         ('force_z', wrench[2]), ('torque_z', wrench[5]),
                         ('depth_ref', diag['depth_ref']), ('heading_ref', diag['heading_ref'])):
            log[key].append(val)
        for i in range(steps_per_control):
            ti = t + i * physics_dt
            dz, dm = disturbance(ti) if disturbance else (0.0, 0.0)
            fz = wrench[2] + plant.heave_lin * w + plant.heave_quad * w * abs(w) \
                + plant.net_buoyancy + dz
            mz = wrench[5] + plant.yaw_lin * r + plant.yaw_quad * r * abs(r) + dm
            w += fz / plant.mass * physics_dt
            r += mz / plant.izz * physics_dt
            z += w * physics_dt
            yaw += r * physics_dt
    return {k: np.asarray(v) for k, v in log.items()}


def simulate_planar(controller, plant, duration, x0=0.0, y0=0.0, z0=-8.0, yaw0=0.0,
                    control_period=0.02, physics_dt=0.001, setpoints=(), disturbance=None,
                    guidance=None, guidance_period=0.1, stop_when=None):
    """Run the controller (and optionally a guidance law) against the planar model.

    setpoints: list of (time, depth, heading, surge), None entries are skipped.
    disturbance: function t -> (force_x body, force_z world, torque_z).
    guidance: function (t, NavState) -> dict with optional 'depth', 'heading',
      'surge' setpoints and any other numeric values to log (e.g. 'mode'),
      called every guidance_period like the follower node.
    stop_when: function (t, guidance output) -> bool, ends the run early.
    Returns a dict of numpy arrays sampled at the control period.
    """
    x, y, z, yaw, u, w, r = x0, y0, z0, yaw0, 0.0, 0.0, 0.0
    controller.reset(State(z, 0.0, 0.0, yaw, w, r, u))
    pending = sorted(setpoints, key=lambda s: s[0])
    log = {k: [] for k in ('t', 'x', 'y', 'z', 'depth', 'yaw', 'u', 'force_x', 'force_z',
                           'torque_z', 'depth_ref', 'heading_ref', 'surge_ref', 'surge_target')}
    steps_per_control = int(round(control_period / physics_dt))
    guidance_every = max(1, int(round(guidance_period / control_period)))
    n_control = int(round(duration / control_period))
    out = {}
    for k in range(n_control + 1):
        t = k * control_period
        while pending and pending[0][0] <= t + 1e-9:
            _, depth, heading, surge = pending.pop(0)
            if depth is not None:
                controller.set_depth_target(depth)
            if heading is not None:
                controller.set_heading_target(heading)
            if surge is not None:
                controller.set_surge_target(surge)
        if guidance is not None and k % guidance_every == 0:
            nav = NavState(t, 'world', x, y, z, 0.0, 0.0, yaw, u, 0.0, w, r)
            out = guidance(t, nav) or {}
            for key, setter in (('depth', controller.set_depth_target),
                                ('heading', controller.set_heading_target),
                                ('surge', controller.set_surge_target)):
                if out.get(key) is not None:
                    setter(out[key])
        wrench, diag = controller.update(State(z, 0.0, 0.0, yaw, w, r, u), control_period)
        row = {'t': t, 'x': x, 'y': y, 'z': z, 'depth': -z, 'yaw': yaw, 'u': u,
               'force_x': wrench[0], 'force_z': wrench[2], 'torque_z': wrench[5],
               'depth_ref': diag['depth_ref'], 'heading_ref': diag['heading_ref'],
               'surge_ref': diag['surge_ref'], 'surge_target': diag['surge_target']}
        for key, val in out.items():
            if key not in ('depth', 'heading', 'surge') and isinstance(val, (int, float)):
                row['g_' + key] = float(val)
        n = len(log['t'])
        for key in set(log) | set(row):
            log.setdefault(key, [math.nan] * n).append(row.get(key, math.nan))
        if stop_when is not None and stop_when(t, out):
            break
        for i in range(steps_per_control):
            ti = t + i * physics_dt
            dx, dz, dm = disturbance(ti) if disturbance else (0.0, 0.0, 0.0)
            fx = wrench[0] + plant.surge_lin * u + plant.surge_quad * u * abs(u) + dx
            fz = wrench[2] + plant.heave_lin * w + plant.heave_quad * w * abs(w) \
                + plant.net_buoyancy + dz
            mz = wrench[5] + plant.yaw_lin * r + plant.yaw_quad * r * abs(r) + dm
            u += fx / plant.surge_mass * physics_dt
            w += fz / plant.mass * physics_dt
            r += mz / plant.izz * physics_dt
            x += u * math.cos(yaw) * physics_dt
            y += u * math.sin(yaw) * physics_dt
            z += w * physics_dt
            yaw += r * physics_dt
    return {k: np.asarray(v) for k, v in log.items()}
