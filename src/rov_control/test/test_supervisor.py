"""Startup, enable/disable and latched faults."""

from rov_control.supervisor import ACTIVE, FAULT, IDLE, WAITING, Supervisor


def ready(sup, now=10.0):
    sup.update(now, now - 0.02, True)


def test_waits_for_clock_state_and_allocator():
    sup = Supervisor()
    sup.update(0.0, None, True)
    assert sup.mode == WAITING and 'clock' in sup.reason
    sup.update(1.0, None, True)
    assert sup.mode == WAITING and 'state' in sup.reason
    sup.update(1.0, 0.98, False)
    assert sup.mode == WAITING and 'allocator' in sup.reason
    sup.update(1.0, 0.98, True)
    assert sup.mode == IDLE


def test_enable_rejected_while_waiting():
    sup = Supervisor()
    ok, msg = sup.request_enable()
    assert not ok and 'not ready' in msg
    assert sup.mode == WAITING


def test_enable_and_disable():
    sup = Supervisor()
    ready(sup)
    assert sup.request_enable()[0]
    assert sup.mode == ACTIVE
    assert sup.request_disable() is True
    assert sup.mode == WAITING
    ready(sup, 10.1)
    assert sup.mode == IDLE


def test_stale_state_faults_and_latches():
    sup = Supervisor(state_timeout=0.25)
    ready(sup)
    sup.request_enable()
    assert sup.update(10.3, 9.98, True) is True
    assert sup.mode == FAULT and 'old' in sup.reason
    ready(sup, 10.4)                      # inputs recover, fault stays latched
    assert sup.mode == FAULT
    ok, _ = sup.request_enable()
    assert not ok
    sup.request_disable()
    ready(sup, 10.5)
    assert sup.mode == IDLE


def test_time_jump_backwards_faults():
    sup = Supervisor()
    ready(sup, 50.0)
    sup.request_enable()
    assert sup.update(0.5, 0.48, True) is True
    assert 'backwards' in sup.reason


def test_lost_allocator_faults():
    sup = Supervisor()
    ready(sup)
    sup.request_enable()
    assert sup.update(10.05, 10.04, False) is True


def test_fault_ignored_when_not_active():
    sup = Supervisor()
    ready(sup)
    assert sup.fault('tilt') is False
    assert sup.mode == IDLE


def test_state_from_future_not_ready():
    sup = Supervisor(future_tolerance=0.2)
    sup.update(1.0, 5.0, True)
    assert sup.mode == WAITING and 'ahead' in sup.reason
