"""Timer-before-IMU ordering, without Gazebo.

The gate's numeric limits stay 0.05 s, 0.15 s, and 0.50 s. A timer that runs
before the sample already queued for this /clock reading withholds immediately,
then reverses that withhold when the sample meets those same limits. A missing
sample is not reversed and does not wait for another clock step.
"""

import time

import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.parameter import Parameter
from sensor_msgs.msg import FluidPressure, Imu
from std_msgs.msg import String

from rov_localization.health import HealthGate
from rov_localization.operational_state_node import OperationalState

pytestmark = pytest.mark.usefixtures('ros')


@pytest.fixture(scope='module')
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


class _Stamp:

    def __init__(self, seconds):
        self.nanoseconds = int(round(float(seconds) * 1e9))

    def to_msg(self):
        from builtin_interfaces.msg import Time
        message = Time()
        message.sec = int(self.nanoseconds // 1_000_000_000)
        message.nanosec = int(self.nanoseconds % 1_000_000_000)
        return message


class _Clock:

    def __init__(self):
        self.seconds = 0.0

    def now(self):
        return _Stamp(self.seconds)


def _values(message):
    status = message.status[0]
    return status.message, {item.key: item.value for item in status.values}


def _fresh(gate, duration=0.60, step=0.02):
    count = int(round(duration / step))
    report = None
    for index in range(count + 1):
        stamp = index * step
        gate.note_magnetometer(True)
        gate.note_imu(stamp)
        gate.note_pressure(stamp)
        report = gate.update(stamp)
    return report


def _dropout_delay(stop, step):
    """Seconds from the last header until publish becomes false. ``stop`` is 'imu' or 'pressure'."""
    gate = HealthGate()
    gate.note_magnetometer(True)
    last = 1.0
    for index in range(101):
        stamp = index * 0.01
        gate.note_imu(stamp)
        gate.note_pressure(stamp)
        report = gate.update(stamp)
        last = stamp
    assert report['publish'] is True
    now = last
    while now < last + 1.0:
        now = round(now + step, 10)
        if stop != 'imu':
            gate.note_imu(now)
        if stop != 'pressure':
            gate.note_pressure(now)
        report = gate.update(now)
        if not report['publish']:
            return now - last, report
    raise AssertionError(f'{stop} dropout was not detected')


def _coarse_delay(stopped, lead):
    """Detection delay from the last header when /clock jumps by 0.10 s and callbacks run first."""
    gate = HealthGate()
    gate.note_magnetometer(True)
    now = 0.0
    last = 0.0
    report = None
    for _ in range(20):
        now = round(now + 0.10, 10)
        last = round(now + lead, 10)
        gate.note_imu(last)
        gate.note_pressure(last)
        report = gate.update(now)
    assert report['publish'] is True
    while now < last + 1.0:
        now = round(now + 0.10, 10)
        if stopped != 'imu':
            gate.note_imu(round(now + lead, 10))
        if stopped != 'pressure':
            gate.note_pressure(round(now + lead, 10))
        report = gate.update(now)
        if not report['publish']:
            return now - last, report
    raise AssertionError(f'coarse {stopped} dropout was not detected')


def test_smooth_clock_detection_delay_matches_the_existing_limits():
    """A 0.01 s clock detects a dropout on the first sample whose age exceeds the timeout.

    Accumulated ``index * 0.01`` lands a few ulps past 0.05 s and 0.15 s, so the
    measured delay is the timeout plus that rounding, still inside one clock step.
    An age the gate computes as less than or equal to the timeout stays fresh.
    """
    imu_delay, imu_report = _dropout_delay('imu', 0.01)
    pressure_delay, pressure_report = _dropout_delay('pressure', 0.01)
    assert HealthGate().imu_timeout < imu_delay < HealthGate().imu_timeout + 0.01
    assert imu_report['imu_age'] == pytest.approx(imu_delay)
    assert imu_report['pressure_age'] == pytest.approx(0.0)
    assert HealthGate().pressure_timeout < pressure_delay < HealthGate().pressure_timeout + 0.01
    assert pressure_report['pressure_age'] == pytest.approx(pressure_delay)
    assert pressure_report['imu_age'] == pytest.approx(0.0)
    assert HealthGate().imu_timeout == 0.05
    assert HealthGate().pressure_timeout == 0.15
    assert HealthGate().recover_after == 0.50


def test_coarse_clock_detection_delay_with_callbacks_before_the_timer():
    """Callbacks-before-timer delay on a 0.10 s clock, measured from the last header.

    A lead that leaves the next evaluation epsilon under the timeout waits one
    more clock step. Over leads 0.00–0.10 s in 0.01 s steps the measured maxima
    are 0.14 s (IMU, lead 0.06 s) and 0.24 s (pressure, lead 0.06 s). The
    lead-0.05 s sample is a few ulps over the timeout, so it trips on that tick
    instead of waiting. Neither maximum exceeds the timeout plus one clock step.
    """
    assert _coarse_delay('imu', 0.0)[0] == pytest.approx(0.10)
    assert _coarse_delay('imu', 0.04)[0] == pytest.approx(0.06)
    assert _coarse_delay('imu', 0.06)[0] == pytest.approx(0.14)
    assert _coarse_delay('imu', 0.08)[0] == pytest.approx(0.12)
    assert _coarse_delay('imu', 0.10)[0] == pytest.approx(0.10)
    assert _coarse_delay('pressure', 0.0)[0] == pytest.approx(0.20)
    assert _coarse_delay('pressure', 0.04)[0] == pytest.approx(0.16)
    assert _coarse_delay('pressure', 0.06)[0] == pytest.approx(0.24)
    assert _coarse_delay('pressure', 0.08)[0] == pytest.approx(0.22)
    assert _coarse_delay('pressure', 0.10)[0] == pytest.approx(0.20)
    imu_delays = [_coarse_delay('imu', lead / 100.0)[0] for lead in range(0, 11)]
    pressure_delays = [_coarse_delay('pressure', lead / 100.0)[0] for lead in range(0, 11)]
    assert max(imu_delays) == pytest.approx(0.14)
    assert max(pressure_delays) == pytest.approx(0.24)
    assert max(imu_delays) < HealthGate().imu_timeout + 0.10
    assert max(pressure_delays) < HealthGate().pressure_timeout + 0.10


def test_timer_before_a_queued_sample_reverses_without_waiting_for_recovery():
    """The original failure: age 0.08 s withholds, then the queued 10.08 s sample is fresh."""
    gate = HealthGate()
    ready = _fresh(gate, duration=10.02, step=0.02)
    assert ready['publish'] is True
    assert ready['level'] == 'NOMINAL'
    stale = gate.update(10.10)
    assert stale['publish'] is False
    assert stale['level'] == 'ERROR'
    assert stale['imu_age'] == pytest.approx(0.08)
    assert stale['pressure_age'] == pytest.approx(0.08)
    assert stale['imu_age'] > gate.imu_timeout
    assert stale['pressure_age'] <= gate.pressure_timeout
    assert stale['recover_remaining'] == pytest.approx(0.50)
    assert gate.has_same_clock_withhold()
    gate.note_imu(10.08)
    gate.note_pressure(10.08)
    same_clock = gate.update(10.10)
    assert same_clock['publish'] is True
    assert same_clock['level'] == 'NOMINAL'
    assert same_clock['imu_age'] == pytest.approx(0.02)
    assert same_clock['pressure_age'] == pytest.approx(0.02)
    assert same_clock['recover_remaining'] == pytest.approx(0.0)
    assert not gate.has_same_clock_withhold()


def test_a_missing_sample_stays_withheld_on_the_same_clock_and_through_recovery():
    gate = HealthGate()
    assert _fresh(gate, duration=10.02, step=0.02)['publish'] is True
    stale = gate.update(10.10)
    assert stale['publish'] is False
    assert stale['recover_remaining'] == pytest.approx(0.50)
    repeated = gate.update(10.10)
    assert repeated['publish'] is False
    assert repeated['imu_age'] == pytest.approx(0.08)
    assert gate.has_same_clock_withhold()
    advanced = gate.update(10.20)
    assert advanced['publish'] is False
    assert advanced['imu_age'] == pytest.approx(0.18)
    for step in range(0, 6):
        stamp = round(10.60 + step * 0.10, 10)
        gate.note_imu(stamp)
        gate.note_pressure(stamp)
        report = gate.update(stamp)
        assert report['publish'] is (step == 5)
        if step < 5:
            assert report['recover_remaining'] == pytest.approx(0.50 - step * 0.10)
    assert gate.recover_after == 0.50


def test_same_clock_reversal_follows_each_sensor_and_ignores_a_prediction_clock():
    def armed():
        gate = HealthGate()
        assert _fresh(gate, duration=10.02, step=0.02)['publish'] is True
        assert gate.update(10.10)['publish'] is False
        return gate

    imu_only = armed()
    imu_only.note_imu(10.08)
    restored = imu_only.update(10.10)
    assert restored['publish'] is True
    assert restored['pressure_age'] == pytest.approx(0.08)

    pressure_only = HealthGate()
    pressure_only.note_magnetometer(True)
    assert _fresh(pressure_only, duration=10.08, step=0.02)['publish'] is True
    pressure_only.note_pressure(9.90)
    withheld = pressure_only.update(10.10)
    assert withheld['publish'] is False
    assert withheld['pressure_age'] == pytest.approx(0.20)
    assert withheld['imu_age'] == pytest.approx(0.02)
    pressure_only.note_pressure(10.08)
    assert pressure_only.update(10.10)['publish'] is True

    both_stale = HealthGate()
    assert _fresh(both_stale, duration=10.00, step=0.02)['publish'] is True
    assert both_stale.update(10.20)['publish'] is False
    both_stale.note_imu(10.16)
    still = both_stale.update(10.20)
    assert still['publish'] is False
    assert still['pressure_age'] == pytest.approx(0.20)
    both_stale.note_pressure(10.16)
    assert both_stale.update(10.20)['publish'] is True

    prediction = armed()
    for now in (10.10, 10.20, 10.30):
        report = prediction.update(now)
        assert report['publish'] is False
        assert report['level'] == 'ERROR'


def test_a_same_clock_glitch_does_not_restart_recovery():
    gate = HealthGate()
    gate.note_magnetometer(True)
    assert _fresh(gate, duration=0.50, step=0.02)['publish'] is True
    assert gate.update(0.56)['publish'] is False
    gate.note_imu(1.00)
    gate.note_pressure(1.00)
    partial = gate.update(1.00)
    assert partial['publish'] is False
    assert partial['recover_remaining'] == pytest.approx(0.50)
    gate.note_imu(1.40)
    gate.note_pressure(1.40)
    assert gate.update(1.40)['publish'] is False
    glitch = gate.update(1.48)
    assert glitch['publish'] is False
    gate.note_imu(1.46)
    gate.note_pressure(1.46)
    resumed = gate.update(1.48)
    assert resumed['publish'] is False
    assert resumed['recover_remaining'] == pytest.approx(0.02)
    gate.note_imu(1.50)
    gate.note_pressure(1.50)
    assert gate.update(1.50)['publish'] is True


def _timer_first_delay(stopped, lead, deliver):
    """Delay from the last accepted header when the timer runs before that clock's sample.

    ``deliver`` notes one queued sample after the premature evaluation. The
    other sensor keeps its lead. ``stopped`` is 'imu', 'pressure', or 'both'.
    """
    gate = HealthGate()
    gate.note_magnetometer(True)
    now = 0.0
    origin = 0.0
    report = None
    for _ in range(20):
        now = round(now + 0.10, 10)
        origin = round(now + lead, 10)
        gate.note_imu(origin)
        gate.note_pressure(origin)
        report = gate.update(now)
    assert report['publish'] is True
    delivered = False
    while now < origin + 1.5:
        now = round(now + 0.10, 10)
        queued = round(now + lead, 10)
        report = gate.update(now)
        accept_stopped = deliver and not delivered
        if stopped != 'imu' or accept_stopped:
            gate.note_imu(queued)
        if stopped != 'pressure' or accept_stopped:
            gate.note_pressure(queued)
        if accept_stopped or stopped != 'both':
            report = gate.update(now)
        if accept_stopped:
            origin = queued
            delivered = True
        if not report['publish']:
            return now - origin
    raise AssertionError(f'timer-first {stopped} dropout was not detected')


def test_timer_first_delivery_does_not_add_detection_delay():
    """A queued sample matches callback-first delay. No sample is detected on this clock."""
    assert _timer_first_delay('imu', 0.0, deliver=False) == pytest.approx(0.10)
    assert _timer_first_delay('pressure', 0.0, deliver=False) == pytest.approx(0.20)
    assert _timer_first_delay('both', 0.0, deliver=False) == pytest.approx(0.10)
    for lead in (0.0, 0.04, 0.06, 0.08, 0.10):
        assert _timer_first_delay('imu', lead, deliver=False) == pytest.approx(
            _coarse_delay('imu', lead)[0])
        assert _timer_first_delay('pressure', lead, deliver=False) == pytest.approx(
            _coarse_delay('pressure', lead)[0])
        assert _timer_first_delay('imu', lead, deliver=True) == pytest.approx(
            _coarse_delay('imu', lead)[0])
    # Lead 0.05 s sits on the pressure timeout. Callback-first trips on a ulp.
    # Accepting that still-fresh queued sample detects on the next clock, at
    # exactly the timeout plus one 0.10 s step.
    assert _timer_first_delay('pressure', 0.05, deliver=True) == pytest.approx(0.25)
    absent_imu = [_timer_first_delay('imu', lead / 100.0, deliver=False) for lead in range(0, 11)]
    absent_pressure = [
        _timer_first_delay('pressure', lead / 100.0, deliver=False) for lead in range(0, 11)]
    queued_pressure = [
        _timer_first_delay('pressure', lead / 100.0, deliver=True) for lead in range(0, 11)]
    assert max(absent_imu) == pytest.approx(0.14)
    assert max(absent_pressure) == pytest.approx(0.24)
    assert max(queued_pressure) == pytest.approx(0.25)
    assert max(absent_imu) < HealthGate().imu_timeout + 0.10
    assert max(queued_pressure) == pytest.approx(HealthGate().pressure_timeout + 0.10)


def test_imu_callback_before_the_timer_does_not_latch_the_same_stamps():
    gate = HealthGate()
    assert _fresh(gate, duration=10.02, step=0.02)['publish'] is True
    gate.note_imu(10.08)
    gate.note_pressure(10.08)
    report = gate.update(10.10)
    assert report['publish'] is True
    assert report['level'] == 'NOMINAL'
    assert report['imu_age'] == pytest.approx(0.02)
    assert report['pressure_age'] == pytest.approx(0.02)


def test_a_timer_first_check_is_not_enough_when_the_last_stamp_is_only_0_02_s_behind():
    gate = HealthGate()
    assert _fresh(gate, duration=10.08, step=0.02)['publish'] is True
    report = gate.update(10.10)
    assert report['imu_age'] == pytest.approx(0.02)
    assert report['publish'] is True


def test_pressure_at_the_same_lag_does_not_open_the_gate_when_the_imu_is_fresh():
    gate = HealthGate()
    assert _fresh(gate, duration=10.08, step=0.02)['publish'] is True
    gate.note_pressure(10.02)
    report = gate.update(10.10)
    assert report['imu_age'] == pytest.approx(0.02)
    assert report['pressure_age'] == pytest.approx(0.08)
    assert report['publish'] is True


def test_node_timer_before_imu_callback_records_the_imu_age():
    clock = _Clock()
    node = OperationalState(parameter_overrides=[
        Parameter('use_sim_time', Parameter.Type.BOOL, False)])
    for timer in list(node.timers):
        node.destroy_timer(timer)
    node.get_clock = lambda: clock
    reports = []
    probe = rclpy.create_node('health_order_probe')
    probe.create_subscription(
        DiagnosticArray, '/rov/localization/health', lambda message: reports.append(message), 10)
    executor = rclpy.executors.SingleThreadedExecutor()
    executor.add_node(probe)

    def publish_and_read():
        before = len(reports)
        node.on_timer()
        deadline = time.time() + 1.0
        while time.time() < deadline and len(reports) == before:
            executor.spin_once(timeout_sec=0.01)
        for _ in range(5):
            executor.spin_once(timeout_sec=0.0)
        assert len(reports) > before
        level, values = _values(reports[-1])
        del reports[:]
        return level, values

    def note(stamp):
        imu = Imu()
        imu.header.stamp = _Stamp(stamp).to_msg()
        pressure = FluidPressure()
        pressure.header.stamp = _Stamp(stamp).to_msg()
        node.on_imu(imu)
        node.on_pressure(pressure)

    try:
        node.on_gate(String(data='ACCEPTED'))
        count = int(round(10.02 / 0.02))
        for index in range(count + 1):
            stamp = index * 0.02
            clock.seconds = stamp
            note(stamp)
            level, values = publish_and_read()
        assert level == 'NOMINAL'
        assert values['publish'] == 'true'
        clock.seconds = 10.10
        level, values = publish_and_read()
        assert level == 'ERROR'
        assert values['publish'] == 'false'
        assert float(values['imu_age']) == pytest.approx(0.08)
        assert float(values['pressure_age']) == pytest.approx(0.08)
        assert float(values['recover_remaining']) == pytest.approx(0.50)
        assert values['vertical_rate_source'] == 'depth_filter'
        note(10.08)
        level, values = publish_and_read()
        assert level == 'NOMINAL'
        assert values['publish'] == 'true'
        assert float(values['imu_age']) == pytest.approx(0.02)
        assert float(values['recover_remaining']) == pytest.approx(0.0)
        clock.seconds = 10.20
        level, values = publish_and_read()
        assert level == 'ERROR'
        assert values['publish'] == 'false'
        assert float(values['imu_age']) == pytest.approx(0.12)
        clock.seconds = 10.30
        estimate = Odometry()
        estimate.header.stamp = _Stamp(10.30).to_msg()
        node.on_estimate(estimate)
        level, values = publish_and_read()
        assert level == 'ERROR'
        assert values['publish'] == 'false'
        assert float(values['imu_age']) == pytest.approx(0.22)
    finally:
        executor.shutdown()
        probe.destroy_node()
        node.destroy_node()
