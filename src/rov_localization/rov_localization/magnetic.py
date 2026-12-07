"""Magnetic-field acceptance.

Magnitude is checked in the sensor frame. Inclination is checked after levelling
the field with the accelerometer, and only while the specific force is near 1 g.
Ground-truth attitude is not an input.

ACCEPTED means the field has been good long enough to trust absolute yaw.
Good samples are still forwarded during the initial wait and during a short
disturbance, so a filter can keep running. Forwarding stops once the field is
rejected.
"""

import math

import numpy as np

from rov_localization.frames import rotation_matrix, rpy_to_quat, wrap_angle


def field_inclination(field_enu):
    """Angle of an ENU field below the horizontal, in radians."""
    horizontal = math.hypot(float(field_enu[0]), float(field_enu[1]))
    return math.atan2(-float(field_enu[2]), horizontal)


def tilt_from_specific_force(specific_force):
    """Roll and pitch from a specific-force reading. Level and at rest is (0, 0, +g)."""
    ax, ay, az = (float(v) for v in specific_force)
    roll = math.atan2(ay, az)
    pitch = math.atan2(-ax, math.hypot(ay, az))
    return roll, pitch


def level_field(field_body, roll, pitch):
    """Rotate a body-frame field into a level frame, leaving yaw untouched."""
    rotation = rotation_matrix(*rpy_to_quat(roll, pitch, 0.0))
    return rotation @ np.asarray(field_body, dtype=float)


class MagneticMonitor:

    def __init__(self, expected_field, magnitude_tolerance=0.10,
                 inclination_tolerance=math.radians(10.0), reject_after=0.20,
                 recover_after=0.50, g=9.80665, accel_tolerance=0.10):
        self.expected = np.asarray(expected_field, dtype=float)
        self.expected_norm = float(np.linalg.norm(self.expected))
        if self.expected_norm < 1e-12:
            raise ValueError('expected magnetic field has zero magnitude')
        self.expected_inclination = field_inclination(self.expected)
        self.magnitude_tolerance = float(magnitude_tolerance)
        self.inclination_tolerance = float(inclination_tolerance)
        self.reject_after = float(reject_after)
        self.recover_after = float(recover_after)
        self.g = float(g)
        self.accel_tolerance = float(accel_tolerance)
        self.trusted = False
        self.good_since = None
        self.bad_since = None
        self.last_stamp = None

    def sample_ok(self, field_body, specific_force):
        field = np.asarray(field_body, dtype=float)
        if not np.all(np.isfinite(field)):
            return False
        magnitude_error = abs(float(np.linalg.norm(field)) / self.expected_norm - 1.0)
        if magnitude_error > self.magnitude_tolerance:
            return False
        specific = np.asarray(specific_force, dtype=float)
        if not np.all(np.isfinite(specific)):
            return False
        if abs(float(np.linalg.norm(specific)) - self.g) / self.g > self.accel_tolerance:
            return True
        roll, pitch = tilt_from_specific_force(specific)
        levelled = level_field(field, roll, pitch)
        error = abs(wrap_angle(field_inclination(levelled) - self.expected_inclination))
        return error <= self.inclination_tolerance

    def update(self, stamp, field_body, specific_force):
        """Return (status, forward_sample). Status is ACCEPTED or REJECTED."""
        timed_out = self.last_stamp is not None and stamp - self.last_stamp > self.reject_after
        self.last_stamp = float(stamp)
        good = (not timed_out) and self.sample_ok(field_body, specific_force)
        self._advance(stamp, good, timed_out)
        forward = good and self.bad_since is None
        return self.status, forward

    def timeout(self, now):
        """Call from a timer when no new sample has arrived."""
        if self.last_stamp is None or now - self.last_stamp > self.reject_after:
            self.trusted = False
            self.good_since = None
            self.bad_since = None if self.last_stamp is None else self.last_stamp
        return self.status

    def _advance(self, stamp, good, timed_out):
        if good:
            self.bad_since = None
            if self.good_since is None:
                self.good_since = float(stamp)
            if not self.trusted and stamp - self.good_since >= self.recover_after:
                self.trusted = True
            return
        self.good_since = None
        if self.bad_since is None:
            self.bad_since = float(stamp)
        if timed_out or stamp - self.bad_since >= self.reject_after:
            self.trusted = False

    @property
    def status(self):
        return 'ACCEPTED' if self.trusted else 'REJECTED'
