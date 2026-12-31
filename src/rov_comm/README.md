# ROV: Raspberry Pi <-> Arduino Mega communication

## 1. Big picture
```
Joystick -> [Raspberry Pi] --USB serial 115200--> [Arduino Mega] -> 4 ESC/thrusters
 Camera+YOLO ->   (brain)   <---- telemetry ------   (muscles)  <- leak, depth, battery sensors
```
- **Pi** = brain: reads joystick, runs vision (pipe detection), decides what to do.
- **Mega** = muscles: only drives motors and reads sensors. It never decides.
- Both modes (manual / autonomous) use the **same command message**, so the Mega
  doesn't care who is driving. Only the Pi switches source.

## 2. Wiring
- Pi USB port -> Mega USB port (shows up as `/dev/ttyACM0`). Gives power + serial.
- ESC signal wires -> Mega pins 2-7 (change in `rov_mega.ino`). ESCs need their own battery power; share GND.
- Leak sensor -> pin 22, depth sensor -> A0, battery divider -> A1.
- Thrusters: 0-3 horizontal (FL, FR, RL, RR), 4-5 vertical.

## 3. Protocol (text lines, easy to debug in a serial monitor)
Format: `$BODY*CS\n`, where CS = XOR of every char of BODY, 2 hex digits. Bad checksum = message ignored.

| Direction | Message | Rate |
|---|---|---|
| Pi -> Mega | `$CMD,seq,mode,surge,sway,heave,yaw*CS` | 20 Hz |
| Mega -> Pi | `$TEL,seq,mode,depth_cm,leak,vbat_mV,flags*CS` | 10 Hz |

- `mode`: 0 DISARM (motors off), 1 MANUAL (joystick), 2 AUTO (pipe).
- axes: -100..100 (surge fwd/back, sway left/right, heave up/down, yaw turn).
- `flags`: bit0 = failsafe active, bit1 = leak.

## 4. Safety (important in water)
- **Failsafe:** Mega stops all motors if no valid CMD for 500 ms (cable/Pi crash). The 20 Hz CMD is also the heartbeat.
- **Leak:** leak sensor HIGH -> motors stop immediately.
- Start in DISARM; must press ARM. B button = emergency stop.
- Auto mode: if pipe is not seen, ROV holds still.

## 5. Files
- `arduino_mega/rov_mega/rov_mega.ino` - firmware: parse, checksum, thruster mixing, sensors, failsafe, telemetry.
- `pi/rov_link.py` - `RovLink` class: background threads send commands and parse telemetry.
- `pi/joystick_control.py` - joystick -> commands; buttons change mode.
- `pi/auto_pipe.py` - autonomous step; **you must connect your YOLO detector** in `get_pipe_detection()`.

## 5b. Autonomous mode (`pi/auto_pipe.py`)
Uses your existing `PipeFinder` (colour-based, `deploy/pi/pipe_finder.py`; calibrate pipe colour first).
- **SEARCH**: pipe not seen -> creep forward slowly.
- **FOLLOW**: yaw = `KP_YAW * x_err` keeps pipe centred; forward at `CRUISE`.
- **END**: pipe lost > 3 s after following >= 2 s -> stop, joystick code returns to MANUAL.
- **Depth hold**: P controller on Mega depth telemetry (locks the depth when AUTO starts).
Tune `CRUISE`, `KP_YAW`, `KP_DEPTH`, `END_LOST_S` at the top of the file.

## 5c. Test without hardware
`cd pi; python sim_mega.py` runs a fake Mega (`sim_mega.py`, same protocol): checks arming, depth change, and failsafe.
`python joystick_control.py --sim` runs the joystick/auto code against the fake Mega.
(Self-test passed on the dev PC.)

## 6. How to test (in order, out of the water, propellers removed!)
1. Upload the .ino with Arduino IDE (board: Mega 2560).
2. On Pi: `pip install pyserial pygame`, then `python rov_link.py /dev/ttyACM0` - you should see telemetry printed.
3. Run `python joystick_control.py`, press A, move sticks, check each thruster direction (flip signs in `applyMix` if reversed).
4. Unplug USB: motors must stop within 0.5 s. Touch the leak sensor with water: motors stop.
5. Test auto mode only after hooking detection.

## 7. To calibrate / TODO
- Pin numbers, depth sensor scaling, battery divider ratio, ESC range (bidirectional ESCs assumed, 1100-1900 us).
- Joystick axis/button numbers (`joystick_control.py`).
- Pins/sensors in `rov_mega.ino` are assumptions (6 ESCs on 2-7, leak 22, depth A0, battery A1) - match to your wiring.
- Auto gains need tuning in water; pipe colour must be calibrated.

## 8. Added sensors (ultrasonic + temperature)
- **Waterproof ultrasonic** (JSN-SR04T style, from your photo): TRIG pin 24, ECHO pin 25, 5V, GND. Gives front distance (front_cm, -1 = no echo). Min range about 25 cm. Sound speed in water is 1480 m/s (air 343): change SOUND_MPS in the .ino when testing in air.
- **DS18B20 temperature probe** (steel tube): data pin 26 with a 4.7k resistor to 5V. Gives temp_c.
- **Pressure sensor**: still on A0 as depth_cm; send me its model to calibrate it.
- Arduino libraries needed: OneWire, DallasTemperature (Library Manager).
## 9. Updated Hardware (4x BTS7960 + MPU-9250/6500 + PipeSonar Dashboard)
- `rov_mega.ino` is now wired for **4x BTS7960** (`RPWM {2,4,6,8}`, `LPWM {3,5,7,9}`, `IS {A0..A3}`), **Solenoid** (pin 22), **LED** (pin 10), **Leak** (pin 28), **Pressure** (`A4`), **Temp Water/Inner** (`A5`/`A6`), and **MPU-9250/6500 IMU** on I2C (`SDA=20`, `SCL=21`).
- Protocol (115200 baud):
  - Pi -> Mega (20 Hz): `CMD,leftSurge,rightSurge,frontLeft,frontRight,ledPwm,emgTrigger` (plus `EMG`, `RST_EMG`, `PING`).
  - Mega -> Pi (20 Hz): `TLM,now_ms,leak,floatieState,pressureRaw,tempWaterRaw,tempInnerRaw,is0,imuOk,roll_d10,pitch_d10`.
- Integrated into the Pi **PipeSonar Web Dashboard** (`http://10.10.10.1` / `http://10.42.0.1`):
  - `GET /api/status` includes live `"rov"` telemetry from `/dev/ttyACM0`.
  - `GET /api/rov/cmd?m0=..&m1=..&m2=..&m3=..&led=..&stop=1&emg=1&rst_emg=1` controls motors, LED, and emergency floatie.
- Deploy anytime from laptop: `python deploy/rov_comm/deploy_comm.py 10.10.10.1`.

