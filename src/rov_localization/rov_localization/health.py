"""Freshness rules for the operational state.

A new EKF stamp is not evidence that the IMU or the pressure sensor is alive.
Publishing stays off until both required sensors have been fresh for the recovery
interval. Magnetometer loss changes the health label and does not, by itself,
stop depth and roll/pitch feedback.
"""

import math


NOMINAL = 'NOMINAL'
HEADING_COASTING = 'HEADING_COASTING'
ERROR = 'ERROR'
# This Gazebo Classic /clock steps by 0.1 s. A live sensor header is often
# ahead of the last sample node.now() has applied; the selector measured that
# lead at 0.061 s for an entire run. The depth/heading controller already
# allows a stamp to lead the clock by 0.2 s for the same reason. This is not
# a stale-data limit and does not change imu_timeout or pressure_timeout.
FUTURE_TOLERANCE = 0.20


class HealthGate:

    def __init__(self, imu_timeout=0.05, pressure_timeout=0.15, recover_after=0.50):
        self.imu_timeout = float(imu_timeout)
        self.pressure_timeout = float(pressure_timeout)
        self.recover_after = float(recover_after)
        self.imu_stamp = None
        self.pressure_stamp = None
        self.magnetometer_accepted = False
        self._withheld = True
        self._fresh_since = None
        # A timer can run before the IMU callback that is already queued for this
        # /clock sample. The first stale result still withholds. The snapshot lets
        # that same clock reading reverse the withhold once the queued sample is
        # noted, and only when the existing freshness limits then pass. A missing
        # sample leaves the snapshot unused, so detection does not wait for
        # another clock step.
        self._clock_id = None
        self._clock_snapshot = None

    def note_imu(self, stamp):
        if stamp is not None and math.isfinite(stamp):
            self.imu_stamp = float(stamp)

    def note_pressure(self, stamp):
        if stamp is not None and math.isfinite(stamp):
            self.pressure_stamp = float(stamp)

    def note_magnetometer(self, accepted):
        self.magnetometer_accepted = bool(accepted)

    def has_same_clock_withhold(self):
        """True when this clock reading withheld before its queued sample was noted."""
        return self._clock_snapshot is not None

    def update(self, now):
        now = float(now)
        clock_id = round(now * 1_000_000_000.0)
        imu_age = self._age(now, self.imu_stamp)
        pressure_age = self._age(now, self.pressure_stamp)
        sensors_ok = imu_age <= self.imu_timeout and pressure_age <= self.pressure_timeout
        if (sensors_ok and self._clock_id == clock_id and self._clock_snapshot is not None):
            self._withheld, self._fresh_since = self._clock_snapshot
            self._clock_snapshot = None
        if not sensors_ok:
            if self._clock_id != clock_id:
                self._clock_snapshot = (self._withheld, self._fresh_since)
                self._clock_id = clock_id
            self._withheld = True
            self._fresh_since = None
            remaining = self.recover_after
        else:
            if self._clock_id != clock_id:
                self._clock_snapshot = None
                self._clock_id = clock_id
            if self._fresh_since is None:
                self._fresh_since = now
            held = now - self._fresh_since
            remaining = max(0.0, self.recover_after - held)
            if self._withheld and held >= self.recover_after:
                self._withheld = False
        publish = sensors_ok and not self._withheld
        if not publish:
            level = ERROR
        elif self.magnetometer_accepted:
            level = NOMINAL
        else:
            level = HEADING_COASTING
        return {
            'level': level,
            'publish': publish,
            'imu_age': imu_age,
            'pressure_age': pressure_age,
            'recover_remaining': remaining,
        }

    @staticmethod
    def _age(now, stamp, future_tolerance=FUTURE_TOLERANCE):
        """Age of a measurement stamp on this node's simulation clock.

        The caller still treats an age above the sensor timeout as stale.
        Those timeouts are not used here. A negative age means the header is
        ahead of the last ``/clock`` sample. Up to ``future_tolerance`` is the
        same simulation clock, because that clock steps by 0.1 s. Anything
        further ahead, including a wall-clock header, is not a measurement on
        this clock.
        """
        if stamp is None or not math.isfinite(stamp) or not math.isfinite(now):
            return math.inf
        age = float(now - stamp)
        if age < -float(future_tolerance):
            return math.inf
        return age
