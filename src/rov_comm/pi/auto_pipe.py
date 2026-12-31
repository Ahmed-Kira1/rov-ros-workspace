"""
auto_pipe.py - Autonomous pipe following using PipeFinder + rov_control.pid.PID.

State machine:
  SEARCH  : pipe not seen yet -> creep forward slowly, hold depth
  FOLLOW  : pipe seen -> PID steer (yaw) to keep it centred, move forward, PID depth hold
  END     : pipe was followed, then lost for END_LOST_S seconds -> stop and report DONE
Returns (surge, sway, heave, yaw) in -100..100 via step().
"""
import sys
import time
from pathlib import Path

_ROOT = Path(__file__).resolve()
for _p in (
    _ROOT.parents[2] / "pi",
    _ROOT.parents[3] / "rov-ros-workspace" / "src" / "rov_control",
    _ROOT.parents[2] / "rov_control",
    _ROOT.parents[2] / "rov_vision" / "pi_deploy",
):
    if _p.exists() and str(_p) not in sys.path:
        sys.path.insert(0, str(_p))

from pipe_finder import PipeFinder  # noqa: E402
try:
    from rov_control.pid import PID  # noqa: E402
except ImportError:
    from pid import PID  # noqa: E402

CRUISE = 30          # forward speed while following
SEARCH_SPEED = 15
END_LOST_S = 3.0     # lost this long after following = end of pipe
MIN_FOLLOW_S = 2.0   # must have followed at least this long before END counts


class AutoPipe:
    def __init__(self, link, camera=None, target_depth_cm=None):
        """camera: cv2.VideoCapture (or anything with .read()). target_depth_cm: None = lock current depth."""
        self.link, self.cam = link, camera
        self.finder = PipeFinder()
        self.target = target_depth_cm
        self.state = "SEARCH"
        self.follow_start = None
        self.last_seen = None
        self.x_err = None
        self._last_t = None
        self._prev_x = 0.0
        self._prev_d = 0.0
        self.yaw_pid = PID(kp=45.0, ki=5.0, kd=10.0, output_limit=60.0, integral_limit=15.0, anti_windup=True)
        self.depth_pid = PID(kp=1.5, ki=0.15, kd=0.5, output_limit=40.0, integral_limit=10.0, anti_windup=True)

    def pipe_offset(self, frame):
        """Horizontal offset of the biggest pipe: -1 (far left) .. 1 (far right), None if not seen."""
        pipes, _ = self.finder.find(frame)
        if not pipes:
            return None
        x1, _, x2, _, _ = pipes[0]
        return ((x1 + x2) / 2) / frame.shape[1] * 2 - 1

    def _depth_cmd(self, dt):
        d = self.link.telemetry.get("depth_cm")
        if d is None:
            return 0.0
        if self.target is None:
            self.target = d
            self._prev_d = 0.0
        err = float(d - self.target)
        rate = (err - self._prev_d) / dt if dt > 1e-4 else 0.0
        self._prev_d = err
        return self.depth_pid.update(err, rate, dt)

    def step(self):
        now = time.time()
        dt = 0.0 if self._last_t is None else min(0.2, max(0.0, now - self._last_t))
        self._last_t = now

        ok, frame = self.cam.read() if self.cam else (False, None)
        self.x_err = self.pipe_offset(frame) if ok else None
        heave = self._depth_cmd(dt)

        if self.x_err is not None:
            self.last_seen = now
            if self.state != "FOLLOW":
                self.state, self.follow_start = "FOLLOW", now
                self.yaw_pid.reset()
                self._prev_x = float(self.x_err)
            x_rate = (self.x_err - self._prev_x) / dt if dt > 1e-4 else 0.0
            self._prev_x = float(self.x_err)
            yaw = self.yaw_pid.update(float(self.x_err), x_rate, dt)
            return (CRUISE, 0, heave, yaw)

        if self.state == "FOLLOW":
            if now - self.last_seen > END_LOST_S and now - self.follow_start > MIN_FOLLOW_S:
                self.state = "END"
                self.yaw_pid.reset()
                return (0, 0, heave, 0)
            return (CRUISE / 2, 0, heave, 0)
        if self.state == "END":
            return (0, 0, heave, 0)
        return (SEARCH_SPEED, 0, heave, 0)

    @property
    def done(self):
        return self.state == "END"
