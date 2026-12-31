"""
rov_link.py - Raspberry Pi side of the Pi <-> Arduino Mega (4x BTS7960) USB serial link.

Protocol (115200 baud, matches rov_mega.ino):
  Pi -> Mega (20 Hz): CMD,leftSurge,rightSurge,frontLeft,frontRight,ledPwm,emgTrigger\n
                      EMG\n | RST_EMG\n | PING\n
  Mega -> Pi (20 Hz): TLM,now_ms,leak,floatieState,pressureRaw,tempWaterRaw,tempInnerRaw,is0[,imuOk,roll_d10,pitch_d10]\n

Usage (live test on Pi):
    python3 rov_link.py              # auto-detects /dev/ttyACM* or /dev/ttyUSB*
    python3 rov_link.py /dev/ttyACM0
"""
import glob
import sys
import threading
import time

DISARM, MANUAL, AUTO = 0, 1, 2


def find_mega_port():
    """Auto-detect Arduino Mega serial port on Raspberry Pi / Linux."""
    for pattern in ("/dev/ttyACM*", "/dev/ttyUSB*"):
        ports = sorted(glob.glob(pattern))
        if ports:
            return ports[0]
    return "/dev/ttyACM0"


def _clamp(v, lo=-100, hi=100):
    return max(lo, min(hi, int(round(v))))


class RovLink:
    def __init__(self, port="auto", baud=115200, ser=None):
        if ser is None:
            import serial
            actual_port = find_mega_port() if port in (None, "", "auto") else port
            self.port = actual_port
            ser = serial.Serial(actual_port, baud, timeout=0.05)
            time.sleep(2.0)  # Arduino Mega resets when USB serial opens
        else:
            self.port = "sim"

        self.ser = ser
        self.telemetry = {}
        self.mode = DISARM
        self._motors = (0, 0, 0, 0)  # leftSurge, rightSurge, frontLeft, frontRight
        self._led_pwm = 0
        self._emg_once = 0
        self._lock = threading.Lock()
        self._run = True
        self._last_rx = 0.0

        threading.Thread(target=self._tx_loop, daemon=True).start()
        threading.Thread(target=self._rx_loop, daemon=True).start()

    @property
    def connected(self) -> bool:
        return (time.time() - self._last_rx) < 1.0

    def set_motors(self, left_surge=0, right_surge=0, front_left=0, front_right=0, led_pwm=None, emg=0):
        """Directly command the 4 BTS7960 thrusters (-100..100)."""
        with self._lock:
            self._motors = (
                _clamp(left_surge),
                _clamp(right_surge),
                _clamp(front_left),
                _clamp(front_right),
            )
            if led_pwm is not None:
                self._led_pwm = _clamp(led_pwm, 0, 255)
            if emg:
                self._emg_once = 1

    def set_command(self, mode, surge=0, sway=0, heave=0, yaw=0):
        """High-level control API (compatible with auto_pipe.py & joystick_control.py).
        Mixes surge/yaw -> Left/Right Surge thrusters, heave -> Front-Left/Right Heave thrusters.
        """
        with self._lock:
            self.mode = mode
            if mode == DISARM:
                self._motors = (0, 0, 0, 0)
            else:
                left = _clamp(surge + yaw)
                right = _clamp(surge - yaw)
                hv = _clamp(heave)
                self._motors = (left, right, hv, hv)

    def set_led(self, pwm: int):
        with self._lock:
            self._led_pwm = _clamp(pwm, 0, 255)

    def trigger_emergency(self):
        with self._lock:
            self._emg_once = 1

    def reset_emergency(self):
        try:
            self.ser.write(b"RST_EMG\n")
        except Exception:
            pass

    def _tx_loop(self):
        """Send CMD at 20 Hz (50 ms) to keep Mega's 500 ms watchdog alive."""
        while self._run:
            with self._lock:
                ls, rs, fl, fr = self._motors
                led = self._led_pwm
                emg = self._emg_once
                self._emg_once = 0
            line = f"CMD,{ls},{rs},{fl},{fr},{led},{emg}\n"
            try:
                self.ser.write(line.encode("ascii"))
            except Exception:
                pass
            time.sleep(0.05)

    def _rx_loop(self):
        while self._run:
            try:
                raw = self.ser.readline()
            except Exception:
                time.sleep(0.05)
                continue
            if not raw:
                continue
            line = raw.decode("ascii", errors="ignore").strip()
            if not line.startswith("TLM,"):
                continue
            f = line.split(",")
            if len(f) < 8:
                continue
            try:
                pressure_raw = int(f[4])
                temp_water_raw = int(f[5])
                temp_inner_raw = int(f[6])
                tel = {
                    "mega_ms": int(f[1]),
                    "leak": bool(int(f[2])),
                    "floatie_state": int(f[3]),
                    "pressure_raw": pressure_raw,
                    "depth_cm": round(pressure_raw * 1000.0 / 1023.0, 1),  # calibrate to your pressure sensor
                    "temp_water_raw": temp_water_raw,
                    "temp_inner_raw": temp_inner_raw,
                    "current_is0": int(f[7]),
                    "mode": self.mode,
                    "t": time.time(),
                }
                if len(f) >= 11:
                    tel["imu_ok"] = bool(int(f[8]))
                    tel["roll_deg"] = int(f[9]) / 10.0
                    tel["pitch_deg"] = int(f[10]) / 10.0
                self.telemetry = tel
                self._last_rx = tel["t"]
            except ValueError:
                continue

    def close(self):
        self.set_command(DISARM)
        time.sleep(0.15)
        self._run = False
        try:
            self.ser.close()
        except Exception:
            pass


if __name__ == "__main__":
    port = sys.argv[1] if len(sys.argv) > 1 else "auto"
    print(f"Connecting to Arduino Mega on {port}...")
    link = RovLink(port)
    print(f"Opened {link.port}. Reading telemetry (Ctrl+C to stop)...")
    try:
        for _ in range(30):
            print("connected=", link.connected, link.telemetry)
            time.sleep(0.25)
    except KeyboardInterrupt:
        pass
    finally:
        link.close()
