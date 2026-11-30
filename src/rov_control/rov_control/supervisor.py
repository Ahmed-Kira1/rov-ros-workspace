"""Controller mode logic: startup, enable/disable and latched faults (no ROS).

  WAITING  inputs not usable yet (no sim clock, no fresh state, no allocator)
  IDLE     ready, not enabled; the controller publishes nothing
  ACTIVE   enabled; the controller publishes wrench commands
  FAULT    an ACTIVE controller lost its inputs or left the safe envelope;
           latched until disabled (enable false), then it returns to IDLE/WAITING

All times are simulation time in seconds.
"""

WAITING, IDLE, ACTIVE, FAULT = 'WAITING', 'IDLE', 'ACTIVE', 'FAULT'


class Supervisor:

    def __init__(self, state_timeout=0.25, future_tolerance=0.2):
        self.state_timeout = state_timeout
        self.future_tolerance = future_tolerance
        self.mode = WAITING
        self.reason = 'starting'
        self.last_now = None

    def readiness(self, now, state_stamp, allocator_connected):
        """None if the inputs are usable, otherwise the reason why not."""
        if now <= 0.0:
            return 'no simulation clock yet'
        if self.last_now is not None and now < self.last_now - 1e-9:
            return 'simulation time jumped backwards'
        if state_stamp is None:
            return 'no state received'
        age = now - state_stamp
        if age > self.state_timeout:
            return f'state is {age:.2f} s old'
        if age < -self.future_tolerance:
            return 'state stamp is ahead of the clock'
        if not allocator_connected:
            return 'no thrust allocator subscribed'
        return None

    def update(self, now, state_stamp, allocator_connected):
        """Periodic check. Returns True if a fault was entered in this call."""
        reason = self.readiness(now, state_stamp, allocator_connected)
        if now > 0.0:
            self.last_now = now
        if self.mode == ACTIVE:
            return self.fault(reason) if reason else False
        if self.mode != FAULT:
            self.mode = WAITING if reason else IDLE
            self.reason = reason or ''
        return False

    def fault(self, reason):
        """Latch a fault if ACTIVE. Returns True if the mode changed."""
        if self.mode != ACTIVE:
            return False
        self.mode = FAULT
        self.reason = reason
        return True

    def request_enable(self):
        if self.mode == ACTIVE:
            return True, 'already active'
        if self.mode == FAULT:
            return False, f'in FAULT ({self.reason}); disable first'
        if self.mode == WAITING:
            return False, f'not ready: {self.reason}'
        self.mode = ACTIVE
        self.reason = ''
        return True, 'enabled'

    def request_disable(self):
        """Returns True if the controller was ACTIVE (a zero wrench should be sent)."""
        was_active = self.mode == ACTIVE
        self.mode = WAITING
        self.reason = 'disabled'
        return was_active
