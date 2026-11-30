"""Discrete PID with output saturation and clamping anti-windup (no ROS).

    u_raw = Kp e + I + Kd de/dt + u_ff          I = integral term (already times Ki)
    I    += Ki e dt   unless the output is saturated and e pushes it further out
    |I|  <= integral_limit
    u     = clamp(u_raw, -output_limit, +output_limit)

The caller passes de/dt directly (reference rate minus measured rate), so the
derivative term never differentiates a setpoint step and needs no filtering
when the velocity comes from the state estimate.
"""

import math


def clamp(value, limit):
    return max(-limit, min(limit, value))


class PID:

    def __init__(self, kp, ki, kd, output_limit, integral_limit, anti_windup=True):
        self.kp = float(kp)
        self.ki = float(ki)
        self.kd = float(kd)
        self.output_limit = float(output_limit)
        self.integral_limit = float(integral_limit)
        self.anti_windup = bool(anti_windup)
        if self.output_limit <= 0.0 or self.integral_limit < 0.0:
            raise ValueError('output_limit must be > 0 and integral_limit >= 0')
        self.integral = 0.0
        self.p = self.d = self.output = 0.0
        self.saturated = False

    def reset(self, integral=0.0):
        self.integral = clamp(float(integral), self.integral_limit)
        self.p = self.d = self.output = 0.0
        self.saturated = False

    def update(self, error, error_rate, dt, feedforward=0.0):
        if not all(math.isfinite(v) for v in (error, error_rate, feedforward)):
            raise ValueError('PID input is not finite')
        self.p = self.kp * error
        self.d = self.kd * error_rate
        if dt > 0.0:
            unsaturated = self.p + self.integral + self.d + feedforward
            winding_up = abs(unsaturated) > self.output_limit and error * unsaturated > 0.0
            if not (self.anti_windup and winding_up):
                self.integral += self.ki * error * dt
            if self.anti_windup:
                self.integral = clamp(self.integral, self.integral_limit)
        unsaturated = self.p + self.integral + self.d + feedforward
        self.output = clamp(unsaturated, self.output_limit)
        self.saturated = self.output != unsaturated
        return self.output
