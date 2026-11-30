"""Tracking metrics for recorded responses (no ROS).

All functions take a time vector t [s] and a response y of the same length.
For headings, pass an unwrapped response (numpy.unwrap) and an unwrapped target.

Definitions:
  rise time        time from 10 % to 90 % of the step
  overshoot        max(0, peak beyond the target) / |step| * 100 %
  settling time    time from the step until the response last leaves the band
                   max(band_rel * |step|, band_abs) around the target
  steady-state err target - mean(y) over the last sse_window seconds
  IAE              integral of |target - y| dt after the step

Path metrics use the horizontal distance to the nearest segment of the
inspection path (cross-track, positive to the left of the path direction) and
the vertical error z - z_path at that point.
"""

import math

import numpy as np


def _integrate(t, y):
    if len(t) < 2:
        return 0.0
    return float(np.sum(0.5 * (y[1:] + y[:-1]) * np.diff(t)))


def _first_crossing(t, frac, level):
    idx = np.nonzero(frac >= level)[0]
    return float(t[idx[0]]) if idx.size else math.nan


def step_metrics(t, y, t_step, y0, target, band_abs, band_rel=0.02, sse_window=10.0,
                 t_end=None):
    """Step response on [t_step, t_end). t_end is the next command on this axis.
    Settling and steady-state error use only that segment, not a later setpoint."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    mask = t >= t_step
    if t_end is not None and math.isfinite(t_end):
        mask = mask & (t < t_end)
    t, y = t[mask], y[mask]
    step = target - y0
    if t.size == 0 or abs(step) < 1e-12:
        raise ValueError('need samples after t_step and a non-zero step')

    frac = (y - y0) / step
    t10 = _first_crossing(t, frac, 0.1)
    t90 = _first_crossing(t, frac, 0.9)
    overshoot = max(0.0, float(np.max(frac)) - 1.0) * 100.0

    band = max(band_rel * abs(step), band_abs)
    err = target - y
    outside = np.nonzero(np.abs(err) > band)[0]
    if outside.size == 0:
        settling = 0.0
    elif outside[-1] == len(t) - 1:
        settling = math.nan
    else:
        settling = float(t[outside[-1] + 1] - t_step)

    window = t >= t[-1] - sse_window
    return {
        'rise_time': t90 - t10,
        'overshoot_pct': overshoot,
        'settling_time': settling,
        'steady_state_error': float(np.mean(err[window])),
        'iae': _integrate(t, np.abs(err)),
        'band': band,
    }


def reference_at(t, ref, t_start):
    """First finite reference at or after t_start, by sample time."""
    t = np.asarray(t, dtype=float)
    ref = np.asarray(ref, dtype=float)
    ok = (t >= t_start) & np.isfinite(t) & np.isfinite(ref)
    if not np.any(ok):
        return math.nan
    return float(ref[np.nonzero(ok)[0][np.argmin(t[ok])]])


def steady_tracking_mask(t, mode, segment, u, surge_target, above=0.15, band=0.02,
                         align_code=1, turn_code=3, track_code=2):
    """Inspection TRACK samples after the acceleration that follows ALIGN or TURN.

    Each TRACK bout that starts from ALIGN or TURN is transient until forward
    speed first lies within `band` of a positive surge target. Samples before
    that instant are excluded. If the bout never enters the band, every sample
    in it is kept, so a failure to accelerate is still scored. Once the band
    has been entered, later samples stay, including slowdowns. The mask is the
    minimum set used for a speed check: it is not a search for a favorable sample.
    """
    t = np.asarray(t, dtype=float)
    mode = np.asarray(mode, dtype=float)
    segment = np.asarray(segment, dtype=float)
    u = np.asarray(u, dtype=float)
    surge_target = np.asarray(surge_target, dtype=float)
    include = np.zeros(t.shape, dtype=bool)
    if t.size == 0:
        return include
    order = np.argsort(t, kind='mergesort')
    bouts = []
    current = None
    prev = None
    for j in order:
        m = mode[j]
        if not np.isfinite(m):
            if current:
                bouts.append(current)
                current = None
            continue
        entered = m == track_code and prev in (align_code, turn_code)
        if m == track_code:
            if current is None or entered:
                if current:
                    bouts.append(current)
                current = [int(j)]
            else:
                current.append(int(j))
        elif current:
            bouts.append(current)
            current = None
        prev = m
    if current:
        bouts.append(current)
    for bout in bouts:
        reached = None
        for j in bout:
            tgt = surge_target[j]
            if (np.isfinite(u[j]) and np.isfinite(tgt) and tgt > 0.0 and u[j] > 0.0
                    and abs(u[j] - tgt) <= band + 1e-9):
                reached = j
                break
        use = bout if reached is None else bout[bout.index(reached):]
        for j in use:
            if (np.isfinite(segment[j]) and segment[j] >= 0.0
                    and np.isfinite(surge_target[j]) and surge_target[j] >= above - 1e-12
                    and np.isfinite(u[j])):
                include[j] = True
    return include


# A cruise sample more than this far from the previous one breaks the sustained interval.
TRACKING_CRUISE_GAP = 0.1


class CruiseTrigger:
    """One sample at a time, the same rule as sustained_cruise_index.

    The runner uses this so a scenario does not re-sort its whole log on every
    executor callback. Samples are assumed to arrive in stamp order, which is
    how the ground-truth log is written.
    """

    def __init__(self, low, high, sustain, max_gap=TRACKING_CRUISE_GAP, track_code=2):
        self.low = float(low)
        self.high = float(high)
        self.sustain = float(sustain)
        self.max_gap = float(max_gap)
        self.track_code = track_code
        self.start_t = None
        self.prev_t = None

    def add(self, t, u, mode, segment):
        """Return this sample's time when it completes the interval, else None."""
        ok = (math.isfinite(t) and math.isfinite(u) and mode == self.track_code
              and math.isfinite(segment) and segment >= 0.0
              and self.low - 1e-9 <= u <= self.high + 1e-9)
        gap = self.prev_t is not None and t - self.prev_t > self.max_gap + 1e-9
        if not ok or gap:
            self.start_t = t if ok else None
            self.prev_t = t if ok else None
        else:
            self.prev_t = t
            if self.start_t is None:
                self.start_t = t
        if (self.start_t is not None and math.isfinite(self.sustain) and self.sustain >= 0.0
                and t - self.start_t >= self.sustain - 1e-9):
            return float(t)
        return None


def sustained_cruise_index(t, u, mode, segment, low, high, sustain, max_gap=TRACKING_CRUISE_GAP,
                           track_code=2):
    """Index of the sample that completes `sustain` seconds of inspection tracking.

    Every sample in the interval is TRACK on segment >= 0, with low <= u <= high,
    and consecutive samples are at most max_gap apart. Stamps decide the order.
    Returns None until the interval is complete. The index is the end of the
    interval, which is the trigger sample.
    """
    t = np.asarray(t, dtype=float)
    u = np.asarray(u, dtype=float)
    mode = np.asarray(mode, dtype=float)
    segment = np.asarray(segment, dtype=float)
    if t.size == 0 or not math.isfinite(sustain) or sustain < 0.0:
        return None
    order = np.argsort(t, kind='mergesort')
    trig = CruiseTrigger(low, high, sustain, max_gap, track_code)
    for j in order:
        if trig.add(float(t[j]), float(u[j]), float(mode[j]), float(segment[j])) is not None:
            return int(j)
    return None


# Disable safety bounds. These judge whether the command was removed. They are
# not a stopping-time requirement.
WRENCH_ZERO_TOL = (1.0, 1.0, 0.1)   # |Fx| N, |Fz| N, |Mz| N·m
THRUST_ZERO_TOL = 1e-3               # |per-thruster command| N


def _series(t, values):
    t = np.asarray(t, dtype=float).reshape(-1)
    values = np.asarray(values, dtype=float)
    if values.ndim == 1:
        values = values.reshape(-1, 1)
    if t.size == 0:
        return t, np.zeros((0, values.shape[1]))
    if values.shape[0] != t.shape[0]:
        raise ValueError('time and command samples have different lengths')
    order = np.argsort(t, kind='mergesort')
    return t[order], values[order]


def settling_delay(t, values, t_cmd, tol):
    """Delay from t_cmd until `values` lie inside `tol` and every later sample stays there.

    `tol` is a scalar or one limit per column. Returns (delay [s], max |value| on the
    settled tail). The delay is nan when the record never settles, and the max is then
    the peak after t_cmd.
    """
    t, values = _series(t, values)
    width = values.shape[1] if values.ndim == 2 and values.shape[1] else 1
    empty = (math.nan, np.full(width, math.nan))
    if t.size == 0 or t_cmd is None or not math.isfinite(float(t_cmd)):
        return empty
    tol = np.asarray(tol, dtype=float)
    if tol.ndim == 0:
        tol = np.full(values.shape[1], float(tol))
    ok = np.all(np.isfinite(values) & (np.abs(values) <= tol + 1e-12), axis=1)
    after = np.nonzero(t >= float(t_cmd) - 1e-12)[0]
    if after.size == 0:
        return empty
    failed = after[~ok[after]]
    if failed.size and (int(failed[-1]) + 1 >= len(t) or not ok[int(failed[-1]) + 1]):
        return math.nan, np.max(np.abs(values[after]), axis=0)
    if failed.size == 0:
        # The first sample after the command may itself be later than t_cmd.
        delay, tail = float(t[after[0]] - float(t_cmd)), after
    else:
        nxt = int(failed[-1]) + 1
        delay, tail = float(t[nxt] - float(t_cmd)), np.arange(nxt, len(t))
    return delay, np.max(np.abs(values[tail]), axis=0)


def merged_settling(arrival_t, arrival_v, sample_t, sample_v, t_cmd, tol):
    """Settling of command arrivals and the samples that show the command still in effect."""
    parts_t, parts_v = [], []
    for ts, vs in ((arrival_t, arrival_v), (sample_t, sample_v)):
        ts = np.asarray(ts, dtype=float).reshape(-1)
        if ts.size == 0:
            continue
        vs = np.asarray(vs, dtype=float)
        if vs.ndim == 1:
            vs = vs.reshape(-1, 1)
        parts_t.append(ts)
        parts_v.append(vs)
    if not parts_t:
        return math.nan, np.array([math.nan])
    return settling_delay(np.concatenate(parts_t), np.vstack(parts_v), t_cmd, tol)


def disable_assessment(sample_t, wrench, thrust, active, u, t_cmd, arrivals):
    """Times and residuals after a controller disable. This does not score a braked stop.

    `wrench` columns are Fx, Fz, Mz. `thrust` is one column per thruster. `active` is 1
    while the controller reports ACTIVE. `arrivals` may hold lists of (time, value)
    for wrench, thrust, status text and navigation text. Status text counts as idle unless
    it starts with ACTIVE, so IDLE and "WAITING: disabled" do not extend the idle time.
    Navigation has aborted when its text starts with ABORTED.
    """
    sample_t = np.asarray(sample_t, dtype=float)
    nan6 = {k: math.nan for k in (
        'wrench_zero_time', 'thrust_zero_time', 'controller_idle_time', 'nav_abort_time',
        'max_reverse_speed', 'speed_at_6s', 'thrust_max_abs_after',
        'wrench_max_fx_after', 'wrench_max_fz_after', 'wrench_max_mz_after')}
    if t_cmd is None or not math.isfinite(float(t_cmd)) or sample_t.size == 0:
        return nan6
    arrivals = arrivals or {}

    def cols(items, width):
        if not items:
            return np.zeros(0), np.zeros((0, width))
        return (np.array([it[0] for it in items], dtype=float),
                np.array([it[1] for it in items], dtype=float).reshape(-1, width))

    def flags(items, pred):
        if not items:
            return np.zeros(0), np.zeros((0, 1))
        return (np.array([it[0] for it in items], dtype=float),
                np.array([[0.0 if pred(it[1]) else 1.0] for it in items], dtype=float))

    wt, wv = cols(arrivals.get('wrench'), 3)
    wrench_delay, wrench_tail = merged_settling(
        wt, wv, sample_t, np.asarray(wrench, dtype=float).reshape(len(sample_t), 3),
        t_cmd, WRENCH_ZERO_TOL)
    # Settled means "not ACTIVE". IDLE and "WAITING: disabled" are idle. Encoding ACTIVE as
    # the settled value would make every later IDLE message look like a new failure.
    st, sv = flags(arrivals.get('status'), lambda text: not str(text).startswith('ACTIVE'))
    idle_delay, _ = merged_settling(st, sv, sample_t, np.asarray(active, dtype=float), t_cmd, 0.5)
    nt, nv = flags(arrivals.get('nav'), lambda text: str(text).startswith('ABORTED'))
    # Sampled navigation state is not in `active`; the status arrivals carry it.
    abort_delay, _ = settling_delay(nt, nv, t_cmd, 0.5) if nt.size else (math.nan, None)
    u = np.asarray(u, dtype=float)
    order = np.argsort(sample_t, kind='mergesort')
    ordered_t, ordered_u = sample_t[order], u[order]
    after = ordered_t >= float(t_cmd) - 1e-12
    uw = ordered_u[after]
    i6 = int(np.searchsorted(ordered_t, float(t_cmd) + 6.0))
    thrust = np.asarray(thrust, dtype=float).reshape(len(sample_t), -1)
    tt, tv = cols(arrivals.get('thrust'), thrust.shape[1])
    thrust_delay, thrust_tail = merged_settling(tt, tv, sample_t, thrust, t_cmd, THRUST_ZERO_TOL)
    return {
        'wrench_zero_time': float(wrench_delay),
        'thrust_zero_time': float(thrust_delay),
        'controller_idle_time': float(idle_delay),
        'nav_abort_time': float(abort_delay),
        'max_reverse_speed': float(max(0.0, -np.min(uw))) if uw.size else math.nan,
        'speed_at_6s': float(ordered_u[i6]) if i6 < len(ordered_t) else math.nan,
        'thrust_max_abs_after': float(np.max(thrust_tail)),
        'wrench_max_fx_after': float(wrench_tail[0]),
        'wrench_max_fz_after': float(wrench_tail[1]) if len(wrench_tail) > 1 else math.nan,
        'wrench_max_mz_after': float(wrench_tail[2]) if len(wrench_tail) > 2 else math.nan,
    }


def _command_runs(target):
    """Half-open [start, end) groups of one commanded value."""
    runs = []
    start = 0
    for i in range(1, len(target) + 1):
        if i == len(target) or abs(target[i] - target[start]) > 1e-4:
            runs.append((start, i))
            start = i
    return runs


def tracking_speed_parts(t, u, target, mask):
    """Separate a steady-tracking mask into the final falling command and everything before it.

    cap_min_speed is the slowest tracked speed before that fall. ramp_speed and ramp_target
    are the last masked sample, where a planned stop is still inside the tracking window.
    A value held for more than 0.5 s is a tracked speed. Shorter repeats are one step of a
    falling command, so a 10 Hz staircase is the ramp and a corner hold is not. A record
    that ends on a held speed has no ramp.
    """
    t = np.asarray(t, dtype=float)
    u = np.asarray(u, dtype=float)
    target = np.asarray(target, dtype=float)
    mask = np.asarray(mask, dtype=bool)
    out = {'cap_min_speed': math.nan, 'ramp_speed': math.nan, 'ramp_target': math.nan}
    idx = np.nonzero(mask)[0]
    if idx.size == 0:
        return out
    idx = idx[np.argsort(t[idx], kind='mergesort')]
    runs = _command_runs(target[idx])

    def held(run):
        return float(t[idx[run[1] - 1]] - t[idx[run[0]]]) > 0.5

    c = len(runs) - 1
    fell = False
    if not held(runs[c]):
        while c > 0 and not held(runs[c]):
            previous = target[idx[runs[c - 1][1] - 1]]
            current = target[idx[runs[c][0]]]
            if not previous > current + 1e-4:
                break
            fell = True
            c -= 1
    if not fell:
        out['cap_min_speed'] = float(np.min(u[idx]))
        return out
    out['cap_min_speed'] = float(np.min(u[idx[:runs[c][1]]]))
    out['ramp_speed'] = float(u[idx[-1]])
    out['ramp_target'] = float(target[idx[-1]])
    return out


def coast_metrics(t, x, y, z, u, force, t_cmd, force_skip=0.5):
    """Motion after thrust is removed. This is not a braked stop.

    Speed and position are taken at t_cmd. Distance is the horizontal path
    travelled after that sample. Command force is the peak |force| once
    force_skip seconds have passed, so the wrench that was current at the
    trigger is not counted as the disabled command.
    """
    t = np.asarray(t, dtype=float)
    x, y, z, u, force = (np.asarray(v, dtype=float) for v in (x, y, z, u, force))
    if t.size == 0 or t_cmd is None or not math.isfinite(float(t_cmd)):
        raise ValueError('no coast command time')
    i = min(int(np.searchsorted(t, t_cmd)), len(t) - 1)
    speed = float(abs(u[i]))
    final = float(abs(u[-1]))
    xs, ys = x[i:], y[i:]
    distance = float(np.sum(np.hypot(np.diff(xs), np.diff(ys)))) if len(xs) > 1 else 0.0
    force_mask = t >= t[i] + force_skip
    peak_force = float(np.nanmax(np.abs(force[force_mask]))) if np.any(force_mask) else math.nan
    uw = u[i:]
    return {
        'speed_at_command': speed,
        'x_at_command': float(x[i]),
        'y_at_command': float(y[i]),
        'z_at_command': float(z[i]),
        'coast_distance': distance,
        'final_speed': final,
        'speed_drop': speed - final,
        'max_abs_force': peak_force,
        'max_reverse_speed': float(max(0.0, -np.min(uw))),
    }


def hold_metrics(t, y, target, t_start=None):
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    if t_start is not None:
        mask = t >= t_start
        t, y = t[mask], y[mask]
    err = np.asarray(target, dtype=float) - y
    return {
        'rms_error': float(np.sqrt(np.mean(err ** 2))),
        'max_abs_error': float(np.max(np.abs(err))),
        'mean_error': float(np.mean(err)),
    }


def disturbance_metrics(t, y, target, t_start, t_end, band):
    """Peak deviation caused by a disturbance acting from t_start to t_end, and
    the time after t_end until the response stays inside the band."""
    t = np.asarray(t, dtype=float)
    y = np.asarray(y, dtype=float)
    mask = t >= t_start
    t, y = t[mask], y[mask]
    err = target - y
    after = t >= t_end
    outside = np.nonzero(after & (np.abs(err) > band))[0]
    if outside.size == 0:
        recovery = 0.0
    elif outside[-1] == len(t) - 1:
        recovery = math.nan
    else:
        recovery = float(t[outside[-1] + 1] - t_end)
    return {
        'max_deviation': float(np.max(np.abs(err))),
        'recovery_time': recovery,
        'iae': _integrate(t, np.abs(err)),
    }


# ---------------------------------------------------------------- path following
def polyline_errors(x, y, z, path):
    """Project each sample onto the polyline `path` (M, 3) in the horizontal plane.

    Returns arrays: cross-track (signed, positive = left of the path direction),
    along-path horizontal arc length of the projection, vertical error z - z_path,
    and the index of the nearest segment.
    """
    px, py, pz = (np.atleast_1d(np.asarray(v, dtype=float)) for v in (x, y, z))
    path = np.asarray(path, dtype=float)
    n = px.size
    best = np.full(n, np.inf)
    cross = np.zeros(n)
    along = np.zeros(n)
    vert = np.zeros(n)
    seg = np.zeros(n, dtype=int)
    start = 0.0
    for k in range(len(path) - 1):
        a, b = path[k], path[k + 1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        h = math.hypot(dx, dy)
        if h < 1e-9:
            frac = np.zeros(n)
        else:
            frac = np.clip(((px - a[0]) * dx + (py - a[1]) * dy) / (h * h), 0.0, 1.0)
        qx, qy = a[0] + frac * dx, a[1] + frac * dy
        dist = np.hypot(px - qx, py - qy)
        better = dist < best - 1e-12
        if h > 1e-9:
            side = np.sign(dx * (py - a[1]) - dy * (px - a[0]))
        else:
            side = np.ones(n)
        best[better] = dist[better]
        cross[better] = (side * dist)[better]
        along[better] = start + (frac * h)[better]
        vert[better] = (pz - (a[2] + frac * (b[2] - a[2])))[better]
        seg[better] = k
        start += h
    return cross, along, vert, seg


def _window(t, t_start, t_end):
    mask = np.ones(len(t), dtype=bool)
    if t_start is not None:
        mask &= t >= t_start
    if t_end is not None:
        mask &= t <= t_end
    return mask


def _stays_inside_after(t, inside, t0):
    """Time after t0 from which `inside` holds until the end (NaN if it never does)."""
    outside = np.nonzero(~inside)[0]
    if outside.size == 0:
        return 0.0
    if outside[-1] == len(t) - 1:
        return math.nan
    return float(t[outside[-1] + 1] - t0)


def path_metrics(t, x, y, z, path, t_start=None, t_end=None, band=0.2):
    """Cross-track and vertical errors to the path inside [t_start, t_end].

    convergence_time: time from t_start until |cross-track| stays below `band`.
    crossover: largest cross-track on the opposite side of the starting error
    (how far the vehicle overshoots the path while converging).
    """
    t = np.asarray(t, dtype=float)
    mask = _window(t, t_start, t_end)
    if not mask.any():
        raise ValueError('no samples in the evaluation window')
    cross, _, vert, _ = polyline_errors(np.asarray(x)[mask], np.asarray(y)[mask],
                                        np.asarray(z)[mask], path)
    tw = t[mask]
    side0 = np.sign(cross[0]) if abs(cross[0]) > band else 0.0
    return {
        'cross_track_rms': float(np.sqrt(np.mean(cross ** 2))),
        'cross_track_max': float(np.max(np.abs(cross))),
        'cross_track_p95': float(np.percentile(np.abs(cross), 95)),
        'vertical_rms': float(np.sqrt(np.mean(vert ** 2))),
        'vertical_max': float(np.max(np.abs(vert))),
        'convergence_time': _stays_inside_after(tw, np.abs(cross) < band, tw[0]),
        'crossover': float(max(0.0, np.max(-side0 * cross))) if side0 else 0.0,
    }


def speed_metrics(u, u_ref, mask=None):
    """Speed error u - u_ref over the samples selected by mask."""
    err = np.asarray(u, dtype=float) - np.asarray(u_ref, dtype=float)
    if mask is not None:
        err = err[np.asarray(mask, dtype=bool)]
    if err.size == 0:
        raise ValueError('no samples selected for the speed error')
    return {
        'speed_error_rms': float(np.sqrt(np.mean(err ** 2))),
        'speed_error_mean': float(np.mean(err)),
        'speed_error_max': float(np.max(np.abs(err))),
    }


def stop_metrics(t, x, y, u, t_cmd, band=0.02):
    """Stopping after a command at t_cmd: time until |u| stays below `band`,
    horizontal distance travelled until then, and the largest reverse speed."""
    t = np.asarray(t, dtype=float)
    mask = t >= t_cmd
    if not mask.any():
        raise ValueError('no samples after the stop command')
    tw, xw, yw, uw = t[mask], np.asarray(x)[mask], np.asarray(y)[mask], np.asarray(u)[mask]
    stop_time = _stays_inside_after(tw, np.abs(uw) < band, t_cmd)
    i = len(tw) - 1 if math.isnan(stop_time) else int(np.searchsorted(tw, t_cmd + stop_time))
    i = min(i, len(tw) - 1)
    return {
        'stop_time': stop_time,
        'stop_distance': float(math.hypot(xw[i] - xw[0], yw[i] - yw[0])),
        'max_reverse_speed': float(max(0.0, -np.min(uw))),
        'final_speed': float(abs(uw[-1])),
    }


# Odometry is 50 Hz. One missed sample is 0.04 s. /clock steps by 0.1 s, so a
# clock reading is not a valid stand-in for the transition stamp: the sample
# used for the stop must fall inside this gap of the odometry stamp.
DONE_SAMPLE_TOLERANCE = 0.05


def done_transition_stamp(events):
    """Simulation stamp of the first DONE status, from odometry header stamps.

    events are ('odom', stamp) or ('status', text) in arrival order. The stamp
    is the newest finite odometry stamp already received, never a ROS /clock
    reading. A later message does not move it. An odometry message that arrives
    late with an earlier stamp does not move it backward. DONE before any
    odometry returns NaN (the transition was seen but has no simulation stamp).
    No DONE status returns None.
    """
    newest = None
    for kind, payload in events:
        if kind == 'odom':
            stamp = float(payload)
            if math.isfinite(stamp) and (newest is None or stamp >= newest):
                newest = stamp
        elif kind == 'status' and str(payload).startswith('DONE'):
            return newest if newest is not None else math.nan
    return None


def first_sample_at_or_after(t, t_event, valid=None, tolerance=DONE_SAMPLE_TOLERANCE):
    """Index of the first valid sample with stamp >= t_event and within tolerance.

    Samples are matched by stamp, not arrival order. Invalid samples are skipped
    only while the next candidate is still inside the tolerance. A later sample
    past the tolerance is not used, including one with a lower speed. Returns
    None when no valid sample falls in [t_event, t_event + tolerance].
    """
    t = np.asarray(t, dtype=float)
    if t.size == 0 or not math.isfinite(t_event):
        return None
    ok = np.isfinite(t)
    if valid is not None:
        ok = ok & np.asarray(valid, dtype=bool)
    for j in np.argsort(t, kind='mergesort'):
        if not ok[j] or t[j] < t_event - 1e-9:
            continue
        if t[j] - t_event > tolerance + 1e-9:
            return None
        return int(j)
    return None


def endpoint_metrics(t, x, y, z, u, path, t_done, drift_window=10.0,
                     sample_tolerance=DONE_SAMPLE_TOLERANCE):
    """End-of-route accuracy.

    When t_done is a simulation stamp, position and speed are taken from the
    first valid odometry sample at or after that stamp, provided it lands
    within sample_tolerance. The post-DONE speed is the largest |u| from that
    sample through drift_window seconds, not the smallest. A missing sample
    inside the tolerance leaves the speed undefined. With no t_done the last
    sample is used, as for a route that never finished.
    """
    t = np.asarray(t, dtype=float)
    x, y, z, u = (np.asarray(v, dtype=float) for v in (x, y, z, u))
    path = np.asarray(path, dtype=float)
    end = path[-1]
    d = path[-1, :2] - path[-2, :2]
    d = d / max(np.linalg.norm(d), 1e-9)
    beyond = (x - end[0]) * d[0] + (y - end[1]) * d[1]
    overshoot = float(max(0.0, np.max(beyond)))

    def unresolved():
        return {
            'end_error': math.nan,
            'end_vertical_error': math.nan,
            'overshoot_past_end': overshoot,
            'drift_after_done': math.nan,
            'speed_after_done': math.nan,
        }

    if t_done is not None and not math.isfinite(t_done):
        return unresolved()
    finished = t_done is not None and math.isfinite(t_done)
    if finished:
        valid = (np.isfinite(t) & np.isfinite(x) & np.isfinite(y) & np.isfinite(z)
                 & np.isfinite(u))
        i = first_sample_at_or_after(t, t_done, valid, sample_tolerance)
        if i is None:
            return unresolved()
    else:
        i = len(t) - 1
    after = (t >= t[i]) & (t <= t[i] + drift_window)
    return {
        'end_error': float(math.hypot(x[i] - end[0], y[i] - end[1])),
        'end_vertical_error': float(z[i] - end[2]),
        'overshoot_past_end': overshoot,
        'drift_after_done': float(np.max(np.hypot(x[after] - x[i], y[after] - y[i]))),
        'speed_after_done': float(np.max(np.abs(u[after]))),
    }
