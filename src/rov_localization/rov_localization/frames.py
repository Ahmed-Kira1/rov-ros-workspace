"""Body and world frames shared with the vehicle controller.

World: ENU, z up. Body: FLU, origin at the centre of mass.
Quaternion (x, y, z, w) rotates body vectors into the world: v_world = R @ v_body.
Euler angles are ZYX (yaw, pitch, roll). These formulas match rov_control.geometry
so estimated feedback uses the same body frame as the validated controller.
"""

import math

import numpy as np


def wrap_angle(angle):
    """Wrap an angle to (-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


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
    """Body-to-world rotation. Raises ValueError on a zero quaternion."""
    norm = math.sqrt(x * x + y * y + z * z + w * w)
    if norm < 1e-12:
        raise ValueError('zero-length quaternion')
    x, y, z, w = x / norm, y / norm, z / norm, w / norm
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


def vertical_rate(roll, pitch, u, v, w):
    """World vertical velocity from body linear velocity, as the controller computes it."""
    return (-math.sin(pitch) * u
            + math.sin(roll) * math.cos(pitch) * v
            + math.cos(roll) * math.cos(pitch) * w)


def operational_body_velocity(quaternion, world_vertical_velocity):
    """Body twist whose only world component is the pressure-observable vertical velocity.

    Horizontal world velocity is withheld. Surge in this vector is not a surge measurement.
    """
    rotation = rotation_matrix(*quaternion)
    world = np.array([0.0, 0.0, float(world_vertical_velocity)])
    return rotation.T @ world
