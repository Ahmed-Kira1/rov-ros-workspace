"""Compare an estimate with ground truth without feeding the truth back.

Horizontal error has the initial offset removed, so the number is drift inside the
odom frame. Nothing here turns that drift into a pass or a fail.
"""

import math

from rov_localization.frames import quat_to_rpy, wrap_angle


def depth_error(estimate_z, truth_z, surface_z=0.0):
    """Estimated depth minus true depth. Both z values are up."""
    return (surface_z - estimate_z) - (surface_z - truth_z)


def attitude_errors(estimate_quaternion, truth_quaternion):
    estimate = quat_to_rpy(*estimate_quaternion)
    truth = quat_to_rpy(*truth_quaternion)
    return tuple(wrap_angle(a - b) for a, b in zip(estimate, truth))


# The published error array ends with the two headers that were scored.
# A recorder must not subtract a row whose stamps are a different estimate.
ERROR_FIELDS = (
    'depth_error', 'roll_error', 'pitch_error', 'yaw_error', 'horizontal_drift',
    'horizontal_position_unvalidated', 'surge_unvalidated',
    'estimate_stamp', 'truth_stamp',
)
ESTIMATE_STAMP_INDEX = 7
TRUTH_STAMP_INDEX = 8
# Two truth headers this close are the same moment. This is the IMU sample
# window, not a wider depth-agreement limit.
TRUTH_PAIR_WINDOW = 0.05
ESTIMATE_PAIR_WINDOW = 1.0e-4


def error_row(depth, roll, pitch, yaw, horizontal, estimate_stamp, truth_stamp):
    """One evaluator sample, including the stamps of the pair it scored."""
    return [
        float(depth), float(roll), float(pitch), float(yaw), float(horizontal),
        1.0, 1.0, float(estimate_stamp), float(truth_stamp),
    ]


def matched_error_delta(local_errors, published, estimate_stamp, truth_stamp,
                         estimate_window=ESTIMATE_PAIR_WINDOW,
                         truth_window=TRUTH_PAIR_WINDOW):
    """Difference of two scores of the same estimate and the same moment.

    Returns None when the published row has no stamps or names another pair.
    An initialization-scale depth error from an earlier stamp is therefore not
    a disagreement with a later sample. A real difference on the matching
    stamps is returned unchanged.
    """
    if published is None or len(published) <= TRUTH_STAMP_INDEX:
        return None
    try:
        published_estimate = float(published[ESTIMATE_STAMP_INDEX])
        published_truth = float(published[TRUTH_STAMP_INDEX])
        local = tuple(float(value) for value in local_errors[:4])
    except (TypeError, ValueError):
        return None
    if not all(math.isfinite(value) for value in (
            published_estimate, published_truth, estimate_stamp, truth_stamp, *local)):
        return None
    if abs(published_estimate - float(estimate_stamp)) > float(estimate_window):
        return None
    if abs(published_truth - float(truth_stamp)) > float(truth_window):
        return None
    return tuple(local[index] - float(published[index]) for index in range(4))


class ScorePairer:
    """Pair a local score with the evaluator row for the same estimate stamp.

    The evaluator publishes after it receives the estimate, so the row is often
    one callback behind the local score. Holding the local score until that row
    arrives compares one simulation time. A row from another estimate is left
    unpaired. Pending scores older than ``horizon_s`` are dropped and counted.
    """

    def __init__(self, horizon_s=1.0):
        self.horizon_s = float(horizon_s)
        self.pending = []
        self.published = None
        self.mismatches = []
        self.dropped = 0
        self.same_estimate_truth_deltas = []

    def add_local(self, errors, estimate_stamp, truth_stamp):
        item = (float(estimate_stamp), float(truth_stamp), tuple(float(value) for value in errors[:4]))
        if not self._consume(item):
            self.pending.append(item)
        self._expire(item[0])

    def add_published(self, published):
        self.published = list(published)
        still = []
        consumed = False
        for item in self.pending:
            if not consumed and self._consume(item):
                consumed = True
            else:
                still.append(item)
        self.pending = still

    def _consume(self, item):
        estimate_stamp, truth_stamp, errors = item
        offsets = _stamp_offsets(self.published, estimate_stamp, truth_stamp)
        if offsets is not None and abs(offsets[0]) <= ESTIMATE_PAIR_WINDOW:
            if abs(offsets[1]) > TRUTH_PAIR_WINDOW:
                self.same_estimate_truth_deltas.append(offsets[1])
        delta = matched_error_delta(errors, self.published, estimate_stamp, truth_stamp)
        if delta is None:
            return False
        self.mismatches.append(delta)
        self.published = None
        return True

    def _expire(self, now_stamp):
        kept = []
        for item in self.pending:
            if float(now_stamp) - item[0] <= self.horizon_s:
                kept.append(item)
            else:
                self.dropped += 1
        self.pending = kept


def _stamp_offsets(published, estimate_stamp, truth_stamp):
    if published is None or len(published) <= TRUTH_STAMP_INDEX:
        return None
    try:
        return (
            float(published[ESTIMATE_STAMP_INDEX]) - float(estimate_stamp),
            float(published[TRUTH_STAMP_INDEX]) - float(truth_stamp),
        )
    except (TypeError, ValueError):
        return None


class HorizontalDrift:
    """Track horizontal error after removing the offset of the first pair."""

    def __init__(self):
        self._offset = None

    def update(self, estimate_xy, truth_xy):
        residual = (float(estimate_xy[0] - truth_xy[0]), float(estimate_xy[1] - truth_xy[1]))
        if self._offset is None:
            self._offset = residual
        return math.hypot(residual[0] - self._offset[0], residual[1] - self._offset[1])
