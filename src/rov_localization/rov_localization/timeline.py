"""Separate a coarse /clock reading from measurement timestamps.

Gazebo Classic publishes /clock in 0.1 s steps. A header can therefore sit
0.09–0.15 s away from node.now() while still being the simulation time of the
sample. That receipt offset is not the IMU freshness limit (0.05 s) or the
pressure freshness limit (0.15 s). Those limits compare measurement stamps
with each other.
"""

import math


# One published /clock step in this Gazebo Classic world.
CLOCK_STEP = 0.10
# Same allowance the depth/heading controller uses for a stamp that leads
# /clock. One clock step plus that margin covers the observed receipt offset.
# It does not replace IMU_MEASUREMENT_LIMIT or PRESSURE_MEASUREMENT_LIMIT.
SAME_CLOCK_LIMIT = 0.20
IMU_MEASUREMENT_LIMIT = 0.05
PRESSURE_MEASUREMENT_LIMIT = 0.15


def _finite(value):
    return value is not None and math.isfinite(float(value))


class SimTimeline:
    """Receipt offsets against /clock, and headers against ground-truth stamps."""

    def __init__(self, reference_topic, history_s=1.0):
        self.reference_topic = reference_topic
        self.history_s = float(history_s)
        self.reference_stamps = []
        self.worst_clock_offset = {}
        self.worst_measurement_distance = {}

    def note(self, topic, stamp, now):
        if not _finite(stamp) or not _finite(now):
            self.worst_clock_offset[topic] = math.inf
            self.worst_measurement_distance[topic] = math.inf
            return
        stamp = float(stamp)
        offset = float(now) - stamp
        previous = self.worst_clock_offset.get(topic)
        if previous is None or abs(offset) > abs(previous):
            self.worst_clock_offset[topic] = offset
        if topic == self.reference_topic:
            self.reference_stamps.append(stamp)
            cutoff = stamp - self.history_s
            self.reference_stamps = [item for item in self.reference_stamps if item >= cutoff]
            return
        if not self.reference_stamps:
            return
        distance = min(abs(stamp - item) for item in self.reference_stamps)
        previous_distance = self.worst_measurement_distance.get(topic)
        if previous_distance is None or distance > previous_distance:
            self.worst_measurement_distance[topic] = distance

    def clock_outliers(self, limit=SAME_CLOCK_LIMIT):
        """Topics whose header was not on this /clock when it was received."""
        return {
            topic: offset for topic, offset in self.worst_clock_offset.items()
            if abs(offset) > float(limit)
        }

    def measurement_outliers(self, topics, limit):
        """Topics whose header matched no recent ground-truth stamp.

        ``limit`` is the existing freshness limit for that sensor. A missing
        sample counts as an outlier so a silent topic cannot pass.
        """
        outliers = {}
        for topic in topics:
            distance = self.worst_measurement_distance.get(topic)
            if distance is None or distance > float(limit):
                outliers[topic] = math.inf if distance is None else distance
        return outliers
