"""Per-axis wrench limits that keep the thrust allocator out of saturation.

The allocator scales all thrusters by one common factor when any thruster would
exceed its limit, so a large yaw torque would also shrink the depth force. The
controller therefore limits each axis so that every combination of the limits
is still produced exactly (scale = 1). This module checks that with the real
allocator (rov_thrust_allocator.allocation, imported read-only).
"""

import itertools
from dataclasses import dataclass

import numpy as np
import yaml

from rov_thrust_allocator.allocation import ThrustAllocator, thrusters_from_params


@dataclass
class WrenchLimits:
    force_x: float    # reserved for the future surge-speed loop [N]
    force_z: float    # [N]
    torque_z: float   # [N m]


def load_vehicle_params(path):
    with open(path, 'r') as f:
        return yaml.safe_load(f)


def worst_case(params, limits):
    """Allocate every corner of the limit box. Returns (smallest scale, largest
    unachievable norm); a feasible budget gives (1.0, ~0)."""
    allocator = ThrustAllocator(thrusters_from_params(params))
    min_scale, max_unach = 1.0, 0.0
    for sx, sz, sm in itertools.product((-1.0, 1.0), repeat=3):
        w = [sx * limits.force_x, 0.0, sz * limits.force_z, 0.0, 0.0, sm * limits.torque_z]
        result = allocator.allocate(w)
        min_scale = min(min_scale, result.scale)
        max_unach = max(max_unach, float(np.linalg.norm(result.unachievable)))
    return min_scale, max_unach


def check_limits(params, limits, tolerance=1e-6):
    """Raise ValueError if the limits could make the allocator scale thrusts."""
    scale, unach = worst_case(params, limits)
    if scale < 1.0 - tolerance or unach > tolerance:
        raise ValueError(
            f'wrench limits {limits} exceed the thruster budget '
            f'(allocator scale {scale:.3f}, unachievable {unach:.3g})')
    return scale
