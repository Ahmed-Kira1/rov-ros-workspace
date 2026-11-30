"""Rate-limited setpoint (reference prefilter, no ROS).

    r_k = r_{k-1} + clamp(r_target - r_{k-1}, -rho dt, +rho dt)

A max_rate of 0 disables the limit: the reference jumps to the target.
For angles the difference is wrapped, so the reference turns the short way.
"""

from rov_control.geometry import wrap_angle


class RateLimitedSetpoint:

    def __init__(self, max_rate, angular=False):
        self.max_rate = float(max_rate)
        self.angular = angular
        self.value = 0.0
        self.target = 0.0
        self.rate = 0.0

    def reset(self, value):
        self.value = self.target = float(value)
        self.rate = 0.0

    def set_target(self, target):
        self.target = wrap_angle(target) if self.angular else float(target)

    def _diff(self):
        d = self.target - self.value
        return wrap_angle(d) if self.angular else d

    def update(self, dt):
        diff = self._diff()
        if self.max_rate <= 0.0 or dt <= 0.0:
            if self.max_rate <= 0.0:
                self.value = self.target
            self.rate = 0.0
            return self.value
        max_step = self.max_rate * dt
        step = max(-max_step, min(max_step, diff))
        self.value += step
        if self.angular:
            self.value = wrap_angle(self.value)
        self.rate = step / dt if abs(diff) > max_step else 0.0
        return self.value
