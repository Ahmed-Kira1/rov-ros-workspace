"""Choose the yaw measurement the EKF is allowed to trust.

Roll and pitch always come from the 6-axis filter. Its yaw is the gyro integral and
keeps updating when the magnetometer stops. The 9-axis yaw is not copied across
just because the magnetic field is valid again: after a gap that filter can step
by several tenths of a radian. The handoff waits until the two headings agree, or
slews toward a settled magnetic heading at a limited rate. Every difference is
wrapped into (-pi, pi], so the boundary at ±pi is the short rotation.
"""

import math

from rov_localization.frames import quat_to_rpy, rpy_to_quat, wrap_angle

ROLL_STD = 0.03
PITCH_STD = 0.03
YAW_STD_ABSOLUTE = 0.05
YAW_STD_COASTING = 0.50
# One magnetic correction stays under the 0.10 rad open-loop acceptance limit.
YAW_AGREE = 0.08
YAW_STABLE_TIME = 0.50
YAW_SETTLED_RATE = 0.05
YAW_CORRECTION_RATE = 0.10


def nine_axis_is_fresh(six_stamp, nine_stamp, timeout):
    """True when the 9-axis header is current against the 6-axis header.

    Both arguments are measurement stamps. The Gazebo ``/clock`` used by
    ``node.now()`` steps by 0.1 s, and the selector's applied clock sat 0.061 s
    behind the 9-axis header for a whole run. A ±0.05 s window around that
    clock therefore rejects every live sample. The stale limit is unchanged:
    a 9-axis sample more than ``timeout`` older than the gyro sample is not
    fresh, and a wall-clock header is not this timeline.
    """
    if six_stamp is None or nine_stamp is None:
        return False
    six_stamp = float(six_stamp)
    nine_stamp = float(nine_stamp)
    if not math.isfinite(six_stamp) or not math.isfinite(nine_stamp):
        return False
    age = six_stamp - nine_stamp
    limit = float(timeout)
    return -limit <= age <= limit


def replace_yaw(quaternion_6axis, yaw):
    """Keep the 6-axis roll and pitch and substitute a recovered yaw."""
    roll, pitch, _yaw = quat_to_rpy(*quaternion_6axis)
    return rpy_to_quat(roll, pitch, yaw)


class YawRecovery:
    """Gyro yaw with a bounded return to a settled magnetic heading."""

    def __init__(self, agree=YAW_AGREE, stable_time=YAW_STABLE_TIME,
                 settled_rate=YAW_SETTLED_RATE, correction_rate=YAW_CORRECTION_RATE):
        self.agree = float(agree)
        self.stable_time = float(stable_time)
        self.settled_rate = float(settled_rate)
        self.correction_rate = float(correction_rate)
        self.yaw_out = None
        self.last_yaw6 = None
        self.relative_history = []
        self.last_stamp = None

    def update(self, stamp, yaw_6axis, yaw_9axis, nine_axis_fresh, magnetometer_accepted):
        """Return yaw, yaw standard deviation, and SIX_AXIS, RECOVERING, or NINE_AXIS."""
        stamp = float(stamp)
        yaw6 = wrap_angle(float(yaw_6axis))
        if self.yaw_out is None:
            self.yaw_out = yaw6
        else:
            self.yaw_out = wrap_angle(self.yaw_out + wrap_angle(yaw6 - self.last_yaw6))
        self.last_yaw6 = yaw6
        dt = 0.0 if self.last_stamp is None else stamp - self.last_stamp
        self.last_stamp = stamp
        if dt < 0.0:
            dt = 0.0

        magnetic = (nine_axis_fresh and magnetometer_accepted and yaw_9axis is not None)
        if not magnetic:
            self._forget_magnetic()
            return self.yaw_out, YAW_STD_COASTING, 'SIX_AXIS'

        relative = wrap_angle(float(yaw_9axis) - yaw6)
        settled = self._settled(stamp, relative)
        if not settled:
            return self.yaw_out, YAW_STD_COASTING, 'SIX_AXIS'

        error = wrap_angle(float(yaw_9axis) - self.yaw_out)
        cap = min(self.agree, self.correction_rate * dt)
        step = min(max(error, -cap), cap)
        self.yaw_out = wrap_angle(self.yaw_out + step)
        remaining = abs(wrap_angle(float(yaw_9axis) - self.yaw_out))
        mode = 'NINE_AXIS' if remaining <= 0.02 else 'RECOVERING'
        return self.yaw_out, YAW_STD_ABSOLUTE, mode

    def _settled(self, stamp, relative):
        """True once the relative heading has stayed within its rate budget.

        The budget is the settled rate times the stability window, not the
        slope between two adjacent samples. A few milliradians of filter
        chatter is a large slope at 50 Hz and would otherwise wipe the window
        on every sample, including after the 9-axis heading has reconverged.
        """
        self.relative_history.append((stamp, float(relative)))
        while (len(self.relative_history) >= 2
               and stamp - self.relative_history[1][0] >= self.stable_time):
            self.relative_history.pop(0)
        if stamp - self.relative_history[0][0] < self.stable_time:
            return False
        unwrapped = [0.0]
        for previous, current in zip(self.relative_history, self.relative_history[1:]):
            unwrapped.append(unwrapped[-1] + wrap_angle(current[1] - previous[1]))
        span = max(unwrapped) - min(unwrapped)
        return span <= self.settled_rate * self.stable_time

    def _forget_magnetic(self):
        self.relative_history = []


def orientation_covariance(yaw_std, roll_std=ROLL_STD, pitch_std=PITCH_STD):
    """Row-major 3x3 covariance for roll, pitch, and yaw."""
    return [
        roll_std * roll_std, 0.0, 0.0,
        0.0, pitch_std * pitch_std, 0.0,
        0.0, 0.0, yaw_std * yaw_std,
    ]
