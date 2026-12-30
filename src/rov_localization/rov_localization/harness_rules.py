"""Pure rules for the estimated-feedback repeatability harness.

The depth-hold reference is the mean of a fixed window of filtered depth.
The window was chosen before the confirmation runs: one second, which is the
interval whose mean sat within a few millimetres of a motionless vehicle while
a single sample did not. It is not adjusted after a result.

Status scoring starts at the first ACTIVE sample in arrival order. An earlier
IDLE sample is ignored even when its timestamp equals that ACTIVE sample.
A FAULT after that sample still fails the run.
"""

import math


HOLD_REFERENCE_WINDOW_S = 1.0
HOLD_REFERENCE_MIN_SAMPLES = 40


def _finite(value):
    return isinstance(value, (int, float)) and math.isfinite(value)


def _status(row):
    if isinstance(row, dict):
        return str(row['status'])
    return str(row[1])


def mean_hold_reference(samples, enable_time, window_s=HOLD_REFERENCE_WINDOW_S,
                        min_samples=HOLD_REFERENCE_MIN_SAMPLES):
    """Mean filtered depth with stamps from ``enable_time - window_s`` through ``enable_time``.

    ``samples`` is a sequence of ``(stamp, depth)`` from the depth filter.
    Ground truth is not an input. Returns ``(mean_depth, sample_count)``.
    """
    if not _finite(enable_time):
        raise ValueError('enable time is not finite')
    if not _finite(window_s) or window_s <= 0.0:
        raise ValueError('reference window must be positive')
    if int(min_samples) != min_samples or min_samples <= 0:
        raise ValueError('minimum sample count must be a positive integer')
    lower = float(enable_time) - float(window_s)
    chosen = []
    for stamp, depth in samples:
        if not _finite(stamp) or not _finite(depth):
            continue
        if lower <= float(stamp) <= float(enable_time):
            chosen.append(float(depth))
    if len(chosen) < int(min_samples):
        raise ValueError(
            f'need {int(min_samples)} filtered-depth samples in {float(window_s):.1f} s, '
            f'got {len(chosen)}')
    return sum(chosen) / len(chosen), len(chosen)


def rows_from_activation(rows):
    """Suffix that starts at the first ACTIVE status, in arrival order."""
    for index, row in enumerate(rows):
        if _status(row).startswith('ACTIVE'):
            return list(rows[index:])
    return []


def active_phase_failed(rows):
    """True when any status after the confirming ACTIVE sample leaves ACTIVE.

    Rows before that sample are not an active-phase failure. A log that never
    reaches ACTIVE is not reported here; the caller checks activation itself.
    """
    active = rows_from_activation(rows)
    return any(not _status(row).startswith('ACTIVE') for row in active)
