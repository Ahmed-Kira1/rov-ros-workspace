"""IMU and pressure measurements synthesized from a pose and a twist.

Specific force follows the ENU accelerometer convention: at rest it reads +g along
world up. The orientation quaternion is not a measurement. Callers mark it invalid.
"""

import numpy as np

from rov_localization.frames import rotation_matrix
from rov_localization.pressure import pressure_pa


class SensorSynthesizer:

    def __init__(self, surface_z=0.0, rho=1000.0, g=9.80665, p_atm=101325.0,
                 pressure_scale=1.0, pressure_bias=0.0, pressure_noise=0.0,
                 gyro_bias=(0.0, 0.0, 0.0), gyro_noise=0.0,
                 accel_bias=(0.0, 0.0, 0.0), accel_noise=0.0,
                 magnetic_field=(0.0, 50e-6, 0.0), mag_noise=0.0, seed=0):
        self.surface_z = float(surface_z)
        self.rho = float(rho)
        self.g = float(g)
        self.p_atm = float(p_atm)
        self.pressure_scale = float(pressure_scale)
        self.pressure_bias = float(pressure_bias)
        self.pressure_noise = float(pressure_noise)
        self.gyro_bias = np.asarray(gyro_bias, dtype=float)
        self.gyro_noise = float(gyro_noise)
        self.accel_bias = np.asarray(accel_bias, dtype=float)
        self.accel_noise = float(accel_noise)
        self.magnetic_field = np.asarray(magnetic_field, dtype=float)
        self.mag_noise = float(mag_noise)
        self.rng = np.random.default_rng(seed)
        self._prev_stamp = None
        self._prev_velocity = None

    def synthesize(self, stamp, position, quaternion, linear, angular, twist_frame):
        """Return gyro, specific force, magnetic field, and pressure.

        `twist_frame` is 'world' for Gazebo Classic p3d and 'body' for a body-frame twist.
        The first sample assumes zero linear acceleration.
        """
        if twist_frame not in ('world', 'body'):
            raise ValueError("twist_frame must be 'world' or 'body'")
        rotation = rotation_matrix(*quaternion)
        linear = np.asarray(linear, dtype=float)
        angular = np.asarray(angular, dtype=float)
        if twist_frame == 'world':
            velocity = linear
            gyro = rotation.T @ angular
        else:
            velocity = rotation @ linear
            gyro = angular
        if self._prev_velocity is None or not stamp > self._prev_stamp:
            acceleration = np.zeros(3)
        else:
            acceleration = (velocity - self._prev_velocity) / (stamp - self._prev_stamp)
        self._prev_stamp = float(stamp)
        self._prev_velocity = velocity.copy()

        gravity = np.array([0.0, 0.0, -self.g])
        specific = rotation.T @ (acceleration - gravity)
        specific = specific + self.accel_bias + self.rng.normal(0.0, self.accel_noise, 3)
        gyro = gyro + self.gyro_bias + self.rng.normal(0.0, self.gyro_noise, 3)
        magnetic = rotation.T @ self.magnetic_field + self.rng.normal(0.0, self.mag_noise, 3)
        depth = self.surface_z - float(position[2])
        pressure = pressure_pa(depth, self.p_atm, self.rho, self.g, self.pressure_scale,
                               self.pressure_bias)
        pressure += float(self.rng.normal(0.0, self.pressure_noise))
        return {
            'gyro': gyro,
            'specific_force': specific,
            'magnetic_field': magnetic,
            'pressure': float(pressure),
            'depth': float(depth),
        }
