"""Hydrostatic pressure and its calibration back to depth.

The simulator and the calibration node do not have to share rho, scale, or bias.
A wrong calibration remains visible as a depth error.
"""

G_STANDARD = 9.80665
P_ATM_STANDARD = 101325.0


def pressure_pa(depth_m, p_atm, rho, g, scale=1.0, bias=0.0):
    """Absolute pressure in pascals. Depth is positive down, in metres."""
    return float(p_atm + scale * rho * g * depth_m + bias)


def depth_m(pressure, p_atm, rho, g, scale=1.0, bias=0.0):
    """Invert the hydrostatic equation. Depth is positive down, in metres."""
    denominator = scale * rho * g
    if denominator == 0.0:
        raise ValueError('pressure calibration scale, density, or gravity is zero')
    return float((pressure - p_atm - bias) / denominator)


def depth_variance(pressure_variance, rho, g, scale=1.0):
    """Propagate a pressure variance in Pa^2 to a depth variance in m^2."""
    denominator = scale * rho * g
    if denominator == 0.0:
        raise ValueError('pressure calibration scale, density, or gravity is zero')
    return float(pressure_variance) / (denominator * denominator)


def vertical_position(depth, surface_z):
    """World/odom z, up, from a positive-down depth and the surface datum."""
    return float(surface_z - depth)
