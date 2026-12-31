"""Unit tests for rov_comm.mega_bridge_node (pure-Python helpers, no ROS runtime needed)."""
import math
from rov_comm.mega_bridge_node import parse_rov_status, roll_pitch_to_quat, wrench_to_motors


def test_wrench_to_motors_forward_and_yaw():
    # Pure forward (10 N out of 20 N -> 50% on both surge motors)
    assert wrench_to_motors(10.0, 0.0, 0.0) == [50, 50, 0, 0]
    # Pure CCW yaw (+1.5 Nm -> right > left)
    m = wrench_to_motors(0.0, 0.0, 1.5)
    assert m[1] > m[0] and m[2] == 0 and m[3] == 0
    # Heave up (+20 N out of 40 N -> +50% on both heave motors)
    assert wrench_to_motors(0.0, 20.0, 0.0) == [0, 0, 50, 50]


def test_roll_pitch_to_quat_unit_norm():
    qx, qy, qz, qw = roll_pitch_to_quat(-130.5, -55.0)
    norm = math.sqrt(qx * qx + qy * qy + qz * qz + qw * qw)
    assert abs(norm - 1.0) < 1e-6


def test_parse_rov_status():
    sample = {
        "rov": {
            "connected": True,
            "port": "/dev/ttyACM0",
            "mode": "AUTO",
            "auto_state": "FOLLOW",
            "motors": [45, 25, 0, 0],
            "tel": {
                "depth_cm": 120.5,
                "pressure_raw": 512,
                "temp_water_raw": 85,
                "temp_inner_raw": 1000,
                "current_is0": 980,
                "leak": False,
                "floatie_state": 0,
                "imu_ok": True,
                "roll_deg": -10.5,
                "pitch_deg": 4.2,
            },
        }
    }
    parsed = parse_rov_status(sample)
    assert parsed["connected"] is True
    assert parsed["depth_cm"] == 120.5
    assert parsed["imu_ok"] is True
    assert parsed["motors"] == [45, 25, 0, 0]


def test_pid_pipe_controller_solves_error():
    from rov_comm.pid_pipe_node import PidPipeController

    ctrl = PidPipeController(cruise_force_x=6.0, depth_hold=True)
    ctrl.set_enabled(True, current_depth_cm=100.0)
    # Pipe to the right (+0.5) & slightly deep (110 cm) -> clockwise yaw (-torque_z) and upward (+force_z)
    fx, fz, tz, dbg = ctrl.step(pipe_x_err=0.5, depth_cm=110.0, now=10.0)
    fx, fz, tz, dbg = ctrl.step(pipe_x_err=0.5, depth_cm=110.0, now=10.1)
    assert dbg["state"] == "FOLLOW"
    assert fx == 6.0 and tz < 0.0 and fz > 0.0
    # Convert wrench -> 4x BTS7960 motors: clockwise yaw means left > right!
    m = wrench_to_motors(fx, fz, tz)
    assert m[0] > m[1] and m[2] > 0 and m[3] > 0, m

