"""The default per-axis limits never make the real allocator scale thrusts."""

import numpy as np
import pytest

from rov_control.depth_heading import ControllerConfig
from rov_control.wrench_budget import WrenchLimits, check_limits, worst_case
from rov_thrust_allocator.allocation import ThrustAllocator, thrusters_from_params

DEFAULT = WrenchLimits(force_x=20.0, force_z=ControllerConfig().force_z_limit,
                       torque_z=ControllerConfig().torque_z_limit)


def test_default_limits_feasible(vehicle_params):
    scale, unach = worst_case(vehicle_params, DEFAULT)
    assert scale == 1.0
    assert unach < 1e-9
    check_limits(vehicle_params, DEFAULT)


def test_excessive_limits_rejected(vehicle_params):
    # 30 N surge + 8 N m yaw needs 15 + 22.2 = 37.2 N on one horizontal thruster
    with pytest.raises(ValueError):
        check_limits(vehicle_params, WrenchLimits(30.0, 40.0, 8.0))
    with pytest.raises(ValueError):
        check_limits(vehicle_params, WrenchLimits(0.0, 70.0, 0.0))


def test_controller_wrench_has_no_unachievable_part(vehicle_params):
    allocator = ThrustAllocator(thrusters_from_params(vehicle_params))
    result = allocator.allocate([0.0, 0.0, 40.0, 0.0, 0.0, -3.0])
    assert np.linalg.norm(result.unachievable) < 1e-9
    assert result.scale == 1.0
    # vertical thrusters share force.z equally, so no pitch torque is produced
    assert result.achieved[4] == pytest.approx(0.0, abs=1e-12)
