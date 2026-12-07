"""Constant-velocity filter for the controller-facing vertical rate.

The EKF publishes /rov/localization/odometry. It does not supply this rate.
Each update uses one pressure-derived depth, its measurement variance, and its
own timestamp. The acceleration spectral density is an initial hypothesis, not
a measured spectrum of the vehicle.

Process noise is the discrete equivalent of continuous white acceleration:
Q = q * [[dt^3/3, dt^2/2], [dt^2/2, dt]]. A repeated stamp is ignored. A stamp
that goes backwards is ignored. A gap longer than max_gap reinitializes, so
the filter does not invent a velocity across that gap.
"""

import math
from collections import namedtuple

import numpy as np


FilterResult = namedtuple(
    'FilterResult',
    ('accepted', 'reason', 'stamp', 'z', 'vertical_rate', 'covariance'))


def stamps_are_synchronized(depth_stamp, orientation_stamp, max_skew):
    """True when two measurement stamps are close enough to publish together.

    The caller still stamps the state with the depth measurement. This does
    not create a timestamp.
    """
    if not math.isfinite(depth_stamp) or not math.isfinite(orientation_stamp):
        return False
    return abs(float(depth_stamp) - float(orientation_stamp)) <= float(max_skew)


class DepthRateFilter:

    def __init__(self, acceleration_spectral_density=0.01, max_gap=0.20,
                 initial_velocity_variance=1.0):
        density = float(acceleration_spectral_density)
        gap = float(max_gap)
        velocity_variance = float(initial_velocity_variance)
        if not math.isfinite(density) or density < 0.0:
            raise ValueError('acceleration spectral density must be finite and non-negative')
        if not math.isfinite(gap) or gap <= 0.0:
            raise ValueError('max measurement gap must be positive')
        if not math.isfinite(velocity_variance) or velocity_variance <= 0.0:
            raise ValueError('initial velocity variance must be positive')
        self.acceleration_spectral_density = density
        self.max_gap = gap
        self.initial_velocity_variance = velocity_variance
        self.stamp = None
        self.z = None
        self.vertical_rate = None
        self._covariance = None

    @property
    def covariance(self):
        if self._covariance is None:
            return None
        return (
            (float(self._covariance[0, 0]), float(self._covariance[0, 1])),
            (float(self._covariance[1, 0]), float(self._covariance[1, 1])),
        )

    def update(self, stamp, z, variance):
        """Incorporate one depth measurement. Returns the filter result."""
        if not math.isfinite(stamp) or not math.isfinite(z) or not math.isfinite(variance):
            return self._result(False, 'bad_measurement')
        if variance <= 0.0:
            return self._result(False, 'bad_measurement')
        if self.stamp is None:
            self._initialize(stamp, z, variance)
            return self._result(True, 'initialized')
        dt = float(stamp) - float(self.stamp)
        if dt == 0.0:
            return self._result(False, 'repeated_stamp')
        if dt < 0.0:
            return self._result(False, 'out_of_order')
        if dt > self.max_gap:
            self._initialize(stamp, z, variance)
            return self._result(True, 'reinitialized')
        self._predict(dt)
        self._correct(z, variance)
        self.stamp = float(stamp)
        return self._result(True, 'updated')

    def _initialize(self, stamp, z, variance):
        self.stamp = float(stamp)
        self.z = float(z)
        self.vertical_rate = 0.0
        self._covariance = np.array([
            [float(variance), 0.0],
            [0.0, self.initial_velocity_variance],
        ])

    def _predict(self, dt):
        transition = np.array([[1.0, dt], [0.0, 1.0]])
        density = self.acceleration_spectral_density
        process = density * np.array([
            [dt ** 3 / 3.0, dt ** 2 / 2.0],
            [dt ** 2 / 2.0, dt],
        ])
        state = transition @ np.array([self.z, self.vertical_rate])
        self.z = float(state[0])
        self.vertical_rate = float(state[1])
        self._covariance = transition @ self._covariance @ transition.T + process

    def _correct(self, z, variance):
        covariance = self._covariance
        innovation_variance = float(covariance[0, 0] + variance)
        if innovation_variance <= 0.0:
            raise ValueError('depth measurement variance is not positive')
        gain = covariance[:, 0] / innovation_variance
        innovation = float(z) - self.z
        corrected = np.array([self.z, self.vertical_rate]) + gain * innovation
        self.z = float(corrected[0])
        self.vertical_rate = float(corrected[1])
        identity = np.eye(2)
        reduced = identity - np.outer(gain, np.array([1.0, 0.0]))
        updated = reduced @ covariance @ reduced.T + np.outer(gain, gain) * float(variance)
        self._covariance = 0.5 * (updated + updated.T)

    def _result(self, accepted, reason):
        return FilterResult(
            accepted, reason, self.stamp, self.z, self.vertical_rate, self.covariance)
