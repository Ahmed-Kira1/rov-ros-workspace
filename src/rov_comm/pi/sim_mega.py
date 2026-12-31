"""
sim_mega.py - Software stand-in for the Arduino Mega (4x BTS7960 CMD/TLM protocol).
Lets you test the Pi code with no hardware:
    python sim_mega.py
"""
import threading
import time


class FakeMega:
    def __init__(self):
        self.motors = [0, 0, 0, 0]
        self.led_pwm = 0
        self.floatie_state = 0
        self.leak = 0
        self.pressure_raw = 100
        self.temp_water_raw = 512
        self.temp_inner_raw = 530
        self.last_cmd = time.time()
        self.start_t = time.time()
        self.out = []
        self.lock = threading.Lock()
        self._run = True
        threading.Thread(target=self._tick, daemon=True).start()

    def write(self, data: bytes):
        for line in data.decode("ascii", errors="ignore").splitlines():
            line = line.strip()
            if line.startswith("CMD,"):
                parts = [int(x) for x in line[4:].split(",")]
                if len(parts) >= 4:
                    self.motors = parts[:4]
                    if len(parts) >= 5:
                        self.led_pwm = parts[4]
                    if len(parts) >= 6 and parts[5] == 1:
                        self.floatie_state = 1
                    self.last_cmd = time.time()
            elif line == "EMG":
                self.floatie_state = 1
                self.last_cmd = time.time()
            elif line == "RST_EMG":
                self.floatie_state = 0
                self.last_cmd = time.time()

    def readline(self) -> bytes:
        time.sleep(0.02)
        with self.lock:
            return self.out.pop(0) if self.out else b""

    def close(self):
        self._run = False

    def _tick(self):
        while self._run:
            time.sleep(0.05)
            failsafe = (time.time() - self.last_cmd) > 0.5
            if failsafe:
                self.motors = [0, 0, 0, 0]
            heave = (self.motors[2] + self.motors[3]) / 2.0
            self.pressure_raw = max(0, min(1023, int(self.pressure_raw - heave * 0.05)))
            now_ms = int((time.time() - self.start_t) * 1000)
            line = (
                f"TLM,{now_ms},{self.leak},{self.floatie_state},"
                f"{self.pressure_raw},{self.temp_water_raw},{self.temp_inner_raw},12,1,15,-20\n"
            )
            with self.lock:
                self.out.append(line.encode("ascii"))


if __name__ == "__main__":
    from rov_link import MANUAL, RovLink

    sim = FakeMega()
    link = RovLink(ser=sim)
    link.set_command(MANUAL, surge=30, heave=50, yaw=10)
    time.sleep(0.6)
    t = link.telemetry
    assert link.connected and t["pressure_raw"] < 100 and t["imu_ok"], t
    assert sim.motors == [40, 20, 50, 50], sim.motors
    print("4-motor + telemetry OK:", t)

    link.trigger_emergency()
    time.sleep(0.2)
    assert link.telemetry["floatie_state"] == 1, link.telemetry
    print("Emergency floatie trigger OK")

    link._run = False  # Stop heartbeat -> failsafe must zero motors within 0.5 s
    time.sleep(0.7)
    assert sim.motors == [0, 0, 0, 0], sim.motors
    print("500 ms failsafe OK")
    sim.close()
