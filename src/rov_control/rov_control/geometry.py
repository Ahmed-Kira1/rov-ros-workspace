"""Frame conventions and conversions (no ROS).

World frame: Gazebo, z up, water surface at z = surface_z. Depth d = surface_z - z.
Body frame: FLU (x forward, y left, z up), origin at the centre of mass.
Orientation: quaternion (x, y, z, w) rotating body vectors into the world frame,
Euler angles in ZYX order (yaw psi, then pitch theta, then roll phi).
Yaw psi is measured counter-clockwise from world +x (ENU yaw, not a compass heading).
"""

import math

import numpy as np


def wrap_angle(a):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(a), math.cos(a))


def quat_to_rpy(x, y, z, w):
    roll = math.atan2(2.0 * (w * x + y * z), 1.0 - 2.0 * (x * x + y * y))
    pitch = math.asin(max(-1.0, min(1.0, 2.0 * (w * y - z * x))))
    yaw = math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
    return roll, pitch, yaw


def rpy_to_quat(roll, pitch, yaw):
    cr, sr = math.cos(roll / 2.0), math.sin(roll / 2.0)
    cp, sp = math.cos(pitch / 2.0), math.sin(pitch / 2.0)
    cy, sy = math.cos(yaw / 2.0), math.sin(yaw / 2.0)
    return (sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy,
            cr * cp * cy + sr * sp * sy)


def rotation_matrix(x, y, z, w):
    """Body-to-world rotation R, so that v_world = R @ v_body."""
    n = math.sqrt(x * x + y * y + z * z + w * w)
    if n < 1e-12:
        raise ValueError('zero-length quaternion')
    x, y, z, w = x / n, y / n, z / n, w / n
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def world_to_body(R, v_world):
    return R.T @ np.asarray(v_world, dtype=float)


def vertical_rate(roll, pitch, u, v, w):
    """World vertical velocity dz/dt from body velocities (third row of R)."""
    return (-math.sin(pitch) * u
            + math.sin(roll) * math.cos(pitch) * v
            + math.cos(roll) * math.cos(pitch) * w)


def yaw_rate(roll, pitch, q, r):
    """Euler yaw rate dpsi/dt from body angular rates q (pitch) and r (yaw)."""
    return (q * math.sin(roll) + r * math.cos(roll)) / math.cos(pitch)


def tilt_compensation(force_world_z, roll, pitch, min_cos=0.7):
    """Body force.z that produces the requested world vertical force.

    The vertical thrusters push along body z, whose vertical component is
    cos(roll) cos(pitch). The divisor is floored at min_cos so a large tilt
    cannot demand an unbounded force.
    """
    return force_world_z / max(math.cos(roll) * math.cos(pitch), min_cos)
