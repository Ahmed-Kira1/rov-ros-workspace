# rov_control

Closed-loop **depth hold**, **heading hold** and **surge-speed** control for the simple
four-thruster ROV (Gazebo Classic 11, ROS 2 Humble), plus a **pipeline waypoint follower**.
The controller computes one body wrench and publishes it on `/rov/cmd_wrench`. The existing
`rov_thrust_allocator` turns it into thruster forces. The follower publishes only setpoints.
The allocator, the Gazebo plugins, the vehicle YAML and all Harmonic files are used unchanged.

The first version validates control against **simulator ground truth**, independently of
perception. Ground truth reaches the controller only through one clearly named adapter
node, so a real state estimator can replace it later without touching the controller.

## 1. Quick start

```bash
cd ~/underwater_ws && source /opt/ros/humble/setup.bash
colcon build --packages-select rov_control && source install/setup.bash

# Terminal 1: Gazebo Classic (headless), allocator, ground-truth adapter, controller
ros2 launch rov_control control_classic.launch.py            # gui:=true for the window

# Terminal 2: enable (holds the current depth and heading), then send setpoints
ros2 service call /rov/controller/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub --once /rov/control/depth_setpoint   std_msgs/msg/Float64 "{data: 7.0}"   # m, down
ros2 topic pub --once /rov/control/heading_setpoint std_msgs/msg/Float64 "{data: 0.785}" # rad
ros2 topic echo /rov/controller/status
ros2 service call /rov/controller/enable std_srvs/srv/SetBool "{data: false}"            # stop
```

Change gains or limits while running (rejected if the limits could saturate the allocator):

```bash
ros2 param set /depth_heading_controller depth.kp 20.0
ros2 param set /depth_heading_controller heading.setpoint_rate 0.0   # disable the prefilter
```

Surge speed (off unless the launch argument or `surge.enabled` is true; the setpoint must
be refreshed at least every 0.5 s, or the speed target returns to zero):

```bash
ros2 launch rov_control control_classic.launch.py surge_enabled:=true
ros2 service call /rov/controller/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic pub -r 10 /rov/control/surge_setpoint std_msgs/msg/Float64 "{data: 0.3}"   # m/s, body x
```

Pipeline inspection (controller with surge, plus the waypoint follower). The follower does
not start until the service call. `route_file` defaults to the Classic pipe schematic.

```bash
ros2 launch rov_control navigation_classic.launch.py autostart:=true   # gui:=true to watch
ros2 service call /rov/navigation/start std_srvs/srv/Trigger
ros2 topic echo /rov/navigation/status          # ALIGN, TRACK, TURN, BRAKE, DONE, ABORTED
ros2 service call /rov/navigation/stop std_srvs/srv/Trigger
```

If a Classic simulation is already running, start only the control part with
`ros2 launch rov_control control_classic.launch.py start_sim:=false`.
Do not drive the ROV manually (teleop on `/rov/cmd_wrench`) while the controller is ACTIVE:
both would publish on the same topic. In IDLE the controller publishes nothing, so manual
driving works as before.

## 2. Architecture

```mermaid
flowchart LR
  subgraph sim [Gazebo Classic, unchanged]
    p3d[p3d ground truth]
    imu[IMU]
    thr[RovThrusterPlugin]
  end
  gt["ground_truth_state (SIMULATION ONLY)"]
  est["future estimator: depth sensor + IMU + DVL"]
  guid["setpoints: ros2 topic pub, scenario_runner, future guidance"]
  ctrl[depth_heading_controller]
  alloc[thrust_allocator, unchanged]
  p3d -->|"/rov/odometry/ground_truth"| gt
  imu -.-> est
  gt -->|"/rov/state"| ctrl
  est -.->|"/rov/state"| ctrl
  guid -->|"depth and heading setpoints"| ctrl
  ctrl -->|"/rov/cmd_wrench"| alloc
  alloc -->|"cmd_thrust x4"| thr
```

Three layers, each replaceable on its own:

| Layer | Now | Later |
|---|---|---|
| State | `ground_truth_state`: Gazebo p3d odometry to `/rov/state` | an estimator publishing the same `/rov/state` (`state_source:=external`) |
| Guidance (setpoints) | `ros2 topic pub`, `scenario_runner` | line-of-sight waypoint guidance along the pipeline |
| Control | depth PID, heading PID | + surge-speed PI (budget already reserved) |

The test tools (`scenario_runner`) always score against `/rov/odometry/ground_truth`
directly, never against `/rov/state`. An estimator is therefore evaluated against the truth.

## 3. Interfaces

| Topic / service | Type | Dir | Meaning |
|---|---|---|---|
| `/rov/state` | `nav_msgs/Odometry` | in | pose in `world`, **twist in the body frame** (REP 105) |
| `/rov/control/depth_setpoint` | `std_msgs/Float64` | in | depth [m], positive down; clamped to [0.5, 9.0] |
| `/rov/control/heading_setpoint` | `std_msgs/Float64` | in | ENU yaw [rad] from world +x (the pipeline axis) |
| `/rov/controller/enable` | `std_srvs/SetBool` | srv | `true`: start holding the current depth/heading; `false`: stop |
| `/rov/cmd_wrench` | `geometry_msgs/Wrench` | out | body FLU wrench, only while ACTIVE, about 50 Hz |
| `/rov/controller/status` | `std_msgs/String` | out | `WAITING: reason`, `IDLE`, `ACTIVE`, `FAULT: reason` (20 Hz) |
| `/rov/controller/debug` | `std_msgs/Float64MultiArray` | out | references, errors, P/I/D terms, saturation flags; field names in `layout.dim[0].label` |

Setpoints are accepted only while ACTIVE (enabling resets them to the current state).
NaN or infinite setpoints are rejected; out-of-range depths are clamped with a warning.

All parameters are in [`config/depth_heading_controller.yaml`](config/depth_heading_controller.yaml)
and documented there.

## 4. Frames and conventions (verified in simulation)

- **World**: Gazebo, z **up**, water surface at `surface_z = 0`. Depth `d = surface_z − z`.
  The loop works on z internally to avoid sign errors.
- **Body**: FLU (x forward, y left, z up), origin at the CoM.
- **Heading** ψ: ZYX yaw from the quaternion, counter-clockwise from world +x (ENU).
  Compass heading would be `π/2 − ψ`.
- **Classic odometry twist is in the world frame.** The ROS 2 p3d plugin publishes
  world-frame velocities (header `world`, child `base_link`), not body-frame ones. This was
  checked: yawed to 84° and driven forward, the twist showed `linear.y = 0.478`,
  `linear.x = 0.046` m/s. The adapter rotates it, `v_b = Rᵀ v_w` and `ω_b = Rᵀ ω_w`
  (`twist_frame: world`; use `body` for the Gazebo Sim OdometryPublisher). Note that
  `inspection_sim/README.md` describes body-frame velocities for the Harmonic setup. On
  Classic, the `u v w` columns of `odom_logger.py` are world-frame.
- Adapter cross-check: the body yaw rate matched the IMU gyro to within 1.2·10⁻³ rad/s, and
  the vertical rate matched the numerically differentiated ground-truth z to within
  2·10⁻³ m/s.
- **Signs checked open loop**: `torque.z > 0` increases ψ; `force.z > 0` increases z (shallower).
- **IMU** (`/rov/imu`, frame `base_link`): orientation is world-referenced (REP 145). It is not
  used yet; it is reserved for the estimator.
- Vertical rate and yaw rate from body velocities:
  `ż = −sinθ·u + sinφ·cosθ·v + cosφ·cosθ·w`, `ψ̇ = (q·sinφ + r·cosφ)/cosθ`.

## 5. Controller

### Degrees of freedom

| Axis | Thrusters | Used |
|---|---|---|
| heave `force.z` | front + rear | depth loop |
| yaw `torque.z` | left vs right | heading loop |
| surge `force.x` | left + right | speed loop, off unless `surge.enabled` (budget 20 N) |
| pitch `torque.y` | front vs rear | 0; passively stable (centre of buoyancy 3 cm above the CoM) |
| sway, roll | none | never commanded (the allocator cannot produce them) |

### Equations (each loop, every state message, dt from the message stamps)

```
reference prefilter:  r_k = r_{k-1} + clamp(r_target − r_{k-1}, −ρ·dt, +ρ·dt)   (angles: wrapped)
error:                e = r − y                                               (heading: wrapped)
PID:                  u = Kp·e + I + Kd·(ṙ − ẏ) + u_ff
anti-windup:          I += Ki·e·dt unless |u| > u_max and e pushes further out;  |I| ≤ I_max
saturation:           u = clamp(u, −u_max, +u_max)
```

- **Depth:** `y = z`, `ẏ = ż`, the output is the world vertical force `F_z^w`, and
  `u_ff = −net_buoyancy`.
  - The body command is `force.z = clamp(F_z^w / max(cosφ·cosθ, 0.7), ±40 N)` (tilt
    compensation).
- **Heading:** `y = ψ`, `ẏ = ψ̇`, the output is `torque.z`, limited to ±3 N m.
- **Surge** (only when `surge.enabled`; otherwise `force.x` is exactly 0): `y = u` (body
  forward speed), no derivative term, and
  `u_ff = M·u̇_ref + D·u_ref + D2·u_ref·|u_ref|` with `M`, `D`, `D2` taken from the vehicle
  YAML (23.8 kg, 5 N s/m, 31.5 N s²/m² on Classic). Output `force.x`, limited to ±20 N.
  The prefilter limits acceleration (`ρ = 0.1 m/s²`). A setpoint is clamped to
  [−0.1, 0.5] m/s, and if none arrives for 0.5 s the target returns to 0.
- **Derivative term:** it uses the measured rate. When the prefilter is off, `ṙ = 0`, so a
  setpoint step causes no derivative kick and nothing is differentiated numerically.

### Gains (pole placement on `M·ÿ + D·ẏ = u`)

PD part critically damped at `ω_n`: `Kp = M·ω_n²`, `Kd = 2·ω_n·M − D`, `Ki = Kp·ω_n/10`.

| Loop | M | D | ω_n | Kp | Ki | Kd | prefilter ρ |
|---|---|---|---|---|---|---|---|
| depth | 23.8 kg | 5 N s/m | 1.0 rad/s | 24 N/m | 2.4 N/(m s) | 43 N s/m | 0.25 m/s |
| heading | 0.497 kg m² | 0.5 N m s/rad | 1.5 rad/s | 1.1 N m/rad | 0.17 | 1.0 N m s/rad | 0.3 rad/s |
| surge | 23.8 kg | 23.9 N s/m at 0.3 m/s | ~0.7 rad/s | 24 N/(m/s) | 12 N/m | none | 0.1 m/s² |

Surge uses PI on the plant linearised at 0.3 m/s (`D_eff = D + 2·D2·u`). With the drag
feedforward the model and a Gazebo smoke step both settle in about 2.8 s with under 1 %
overshoot. The formal S scenarios have not been run as a suite yet (section 11).

M and D come from `simple_rov.yaml`, without added mass, because Classic does not apply it.
For the Harmonic model (M = 43.8 kg, Iz = 0.557 kg m²) these gains remain stable (depth ζ
about 0.74). Recompute them with the same formulas before use.

The integral term makes the closed-loop zero `−Ki/Kp` sit near a slow pole. A raw setpoint
step therefore overshoots by about 15–17 %. The rate-limited reference prefilter reduces this
to about 5 % and keeps large steps out of saturation. This is the reason the prefilter is on
by default.

### Output limits and the allocator

The allocator scales **all** thrusters by one factor when any thruster would exceed ±30 N,
so a large yaw torque would also shrink the depth force. The per-axis limits are chosen so
that this never happens:

- vertical thrusters: `40/2 = 20 N`;
- horizontal thrusters: `20/2 + 3/0.36 = 18.3 N`.

At startup, and on every limit change, the node checks all corners of the limit box with the
real `ThrustAllocator`, which it imports read-only. It refuses limits that would give
`scale < 1`.

## 6. Safety and simulated time

| Mode | Meaning | Publishes |
|---|---|---|
| WAITING | no `/clock`, no fresh `/rov/state`, or no allocator subscribed | nothing |
| IDLE | ready, not enabled (manual driving still possible) | nothing |
| ACTIVE | enabled | `/rov/cmd_wrench` at the state rate |
| FAULT | latched; cleared by `enable false` | one zero wrench on entry |

FAULT is entered from ACTIVE on any of these conditions:

- state older than 0.25 s;
- NaN in the state;
- simulation time jumping backwards (`/reset_simulation`);
- `|roll|` or `|pitch|` > 0.5 rad;
- depth < 0 or > 9.5 m;
- loss of the allocator.

There are three independent stop layers:

1. the controller (zero on fault, on disable and on shutdown);
2. the allocator (0.5 s timeout);
3. the thruster plugin (0.5 s timeout).

**Simulated time.** All nodes use `use_sim_time`. Gazebo Classic publishes `/clock` at only
**10 Hz** (measured: 0.1 s steps, real-time factor 1.00). A controller driven by a sim-time
timer would therefore run in bursts. Instead, the control step runs on each 50 Hz state
message, and `dt` is the difference of the message stamps (exactly 0.02 s):

- `dt ≤ 0` skips the step;
- a backwards stamp faults;
- `dt > 0.2 s` skips integration.

The watchdog runs on a steady (wall) timer, so the mode is reported even before `/clock`
exists. Ages are computed in simulation time, so a paused simulation does not cause a fault.

## 7. Tests

### Unit and model-in-the-loop tests (no simulator)

```bash
colcon test --packages-select rov_control && colcon test-result --verbose
```

There are 61 tests. They cover:

- PID terms and anti-windup;
- frame conversions and angle wrapping;
- control-law signs, limits and unsupported axes;
- the wrench budget against the real allocator;
- the supervisor (startup, enable/disable, latched faults);
- the metric definitions on analytic responses;
- the closed loop against 1-DOF heave/yaw models built from the vehicle YAML, including
  quadratic drag and saturation. This last group provides the predictions in the table below.

### Simulation tests

```bash
ros2 launch rov_control control_classic.launch.py                       # terminal 1
ros2 run rov_control scenario_runner all --repeat 3                     # terminal 2
ros2 run rov_control plot_results ~/underwater_ws/log/control_tests/T2a_depth_step_up_1m_run1.csv
```

Each run does the following:

1. Disables the controller and calls `/reset_world` (ROV at rest, 8 m depth, heading 0).
2. Enables the controller and applies the scenario's controller parameters.
3. Records 50 Hz ground truth while setpoint steps or disturbances
   (`/apply_link_wrench`, world frame) are applied.
4. Restores the parameters.

Outputs are one CSV per run and `summary.csv`. Scenarios and pass criteria are in
[`config/test_scenarios.yaml`](config/test_scenarios.yaml). Every run also requires the
controller to stay ACTIVE throughout, and `achieved_wrench` to equal `cmd_wrench` (that is,
the allocator never scaled the command).

Metric definitions:

- **Rise time:** 10 % to 90 % of the step.
- **Overshoot:** peak beyond the target divided by `|step|`.
- **Settling time:** last exit from the band `max(2 %·|step|, 5 cm)` for depth, or
  `max(2 %, 2°)` for heading.
- **Steady-state error (SSE):** mean error over the last 10 s.
- **Disturbance recovery:** time from the end of the disturbance until the response stays
  inside the band.

#### Measured results (Gazebo Classic, ground truth, 3 repeats each, all 57 runs PASS)

The spread between repeats was below 0.1 % on every metric, so one value is given. "Model"
is the model-in-the-loop prediction from `test_closed_loop_model.py`. SSE is the mean error
over the last 10 s of the run. It is the slow integral pole still converging, not a true
steady-state offset.

| Scenario | Overshoot | Settling | Rise | SSE | Model (OS / Ts) |
|---|---|---|---|---|---|
| T2a depth +1 m (prefiltered) | 5.26 % | 10.34 s | 3.49 s | 0.45 cm | 5.3 % / 10.3 s |
| T2b depth −1 m | 5.26 % | 10.34 s | 3.49 s | −0.45 cm | 5.3 % / 10.3 s |
| T2c depth +1 m (raw step) | 17.03 % | 19.82 s | 3.30 s | 1.38 cm | 17.0 % / 19.8 s |
| T2d depth 5 m (ramped) | 3.49 % | 29.50 s | 15.52 s | 0.71 cm | 3.5 % / 29.5 s |
| T3a heading 45° | 5.87 % | 7.48 s | 2.16 s | −0.18° | 5.9 % / 7.5 s |
| T3b heading 90° | 5.11 % | 12.47 s | 4.04 s | 0.17° | 5.2 % / 12.5 s |
| T3c heading 170° → −170° (wrap) | 6.61 % | 1.68 s | 1.28 s | −0.07° | 6.2 % / 1.7 s |
| T3d heading 45° (raw step) | 15.16 % | 12.10 s | 1.74 s | −0.45° | 15.2 % / 12.1 s |
| T4a heading 90° at constant depth | 5.15 % | 12.50 s | 4.04 s | −0.17° | depth error 0.0 mm |
| T4b depth +1 m and heading 45° together | 5.26 % / 5.87 % | 10.34 s / 7.48 s | 3.49 s / 2.16 s | 0.45 cm / −0.02° | same as T2a / T3a |
| T6a 5 m raw step, anti-windup ON | 6.77 % | 24.70 s | 6.38 s | 0.36 cm | 6.8 % (saturated 5.3 % of time) |
| T6b 5 m raw step, anti-windup OFF | 28.00 % | 33.86 s | 5.36 s | 1.22 cm | 28.0 % (saturated 9.4 % of time) |

| Disturbance / hold scenario | Peak deviation | Recovery | Model |
|---|---|---|---|
| T5a 5 N down for 3 s | 15.6 cm | 2.04 s | 15.6 cm / 2.0 s |
| T5b 5 N up for 3 s | 15.6 cm | 2.04 s | 15.6 cm / 2.0 s |
| T5c 0.3 N m yaw for 3 s | 12.9° | 9.54 s | 12.9° / 9.6 s |
| T5d constant 3 N from t = 5 s | 10.3 cm | 11.8 s, then 0.02 mm max error | 10.3 cm |
| T1 hold (no disturbance) | 0.36 mm max | – | 0 (Classic is exactly neutral) |
| T1b hold with +1.96 N buoyancy, cancelled by feedforward | 0.54 mm max | – | 0 |
| T7a NaN setpoint, 50 m setpoint | NaN ignored, 50 m clamped to 9.0 m, final error 0 | – | – |

The allocator never scaled a command (`allocator_mismatch` = 0) and the controller stayed
ACTIVE in every run. Anti-windup reduces the overshoot of a saturating 5 m step from 28 % to
6.8 % and shortens settling by 9 s.

Test-runner details that matter for reproducing these numbers:

- `/apply_link_wrench` needs `start_time` set to the current simulation time, or a finite
  pulse ends immediately. The T5 criteria have lower bounds on the deviation, so a
  disturbance that silently did nothing fails the test.
- The runner waits 1 s before `/reset_world` so the previous run's motion has died out.
  Hold tests are scored against the controller's reference at the start of the run.

Plots: `ros2 run rov_control plot_results <run.csv>` writes a PNG next to the CSV
(depth, heading, commanded/achieved wrench, disturbance).

### Safety tests (run by hand on the live stack, results measured)

| Test | Expected | Measured |
|---|---|---|
| kill `ground_truth_state` while ACTIVE | FAULT before the 0.5 s allocator timeout, zero wrench | `FAULT: state is 0.33 s old` after ≤ 0.36 s sim; last command (0, 0) |
| enable while FAULT / while WAITING | rejected | `in FAULT (...); disable first` / `not ready: state is 1.23 s old` |
| `kill -9` controller while thrusting | allocator zero after 0.5 s | zero 0.50 s after the last command |
| Ctrl+C controller while ACTIVE | zero wrench on shutdown | last command (0, 0) |
| `/reset_simulation` while ACTIVE | FAULT | `FAULT: simulation time jumped backwards`; disable gives IDLE |
| NaN depth setpoint, 50 m setpoint | ignored / clamped to 9 m | see T7a in the table |
| yaw limit 20 N m via `ros2 param set` | rejected | `allocator scale 0.458`, rejected |

## 8. Files

| File | Content |
|---|---|
| `rov_control/geometry.py` | quaternion/Euler, rotation, angle wrap, rates, tilt compensation |
| `rov_control/pid.py` | PID with saturation and clamping anti-windup |
| `rov_control/reference.py` | rate-limited setpoint (prefilter) |
| `rov_control/depth_heading.py` | depth, heading and surge loops and the wrench (no ROS) |
| `rov_control/wrench_budget.py` | limit check with the real allocator |
| `rov_control/supervisor.py` | WAITING / IDLE / ACTIVE / FAULT logic (no ROS) |
| `rov_control/controller_node.py` | ROS wrapper of the above |
| `rov_control/ground_truth_state_node.py` | simulation-only state source |
| `rov_control/plant_model.py` | 1-DOF heave/yaw model and a planar surge model |
| `rov_control/metrics.py` | step, hold, path, stop and speed metrics |
| `rov_control/route.py`, `inspection_path.py` | pipe schematic loader; centerline to camera path |
| `rov_control/guidance.py`, `nav_state.py` | line-of-sight follower (no ROS); state interface |
| `rov_control/waypoint_follower_node.py` | ROS wrapper: setpoints only, never a wrench |
| `rov_control/scenario_runner.py`, `plot_results.py` | Gazebo test runner and plots |
| `config/depth_heading_controller.yaml` | gains, limits, timeouts, surge section |
| `config/waypoint_follower.yaml`, `config/routes/` | guidance parameters and pipe schematics |
| `config/test_scenarios.yaml` | T, S, R and W scenarios and pass criteria |
| `launch/control_classic.launch.py` | Classic sim + allocator + adapter + controller |
| `launch/navigation_classic.launch.py` | the above with surge on, plus the follower |

## 9. Next steps

Surge-speed control and the waypoint follower are implemented (section 11). Still open:

- **Run the S/R/W Gazebo scenarios** in `config/test_scenarios.yaml`. The definitions and
  pass limits are in place. Only a W1 smoke run and a manual S1 check have been recorded.
- **Estimator instead of ground truth.** Publish `/rov/state` with the same convention from a
  depth (pressure) sensor, the IMU and later a DVL, for example with `robot_localization`.
  Launch with `state_source:=external`. Both the controller and the follower read that topic
  and nothing else. With noisy velocities, filter the D-term input or lower Kd.
- **Map frame.** Route files carry a `frame_id`. Today it is `world`. A later localization
  node publishes `/rov/state` in `map` and the route file uses `frame_id: map`. The follower
  rejects a mismatch.

## 10. Limitations

- Classic buoyancy is exactly neutral and there is no current. The plain hold test (T1)
  therefore needs zero thrust. T1b, T4a and T5 are the meaningful hold tests.
- Classic has no added mass. Gains tuned here are faster than they would be on the Harmonic
  model. Retune and re-run the scenarios there.
- Thrust is ideal (no thruster dynamics or dead band), and the ground truth is perfect.
  Expect slower and noisier behaviour with real sensors.
- The waypoint routes `test_l_turn`, `test_zigzag`, `test_slope` and `test_offset` are not
  pipes in the Classic world. The vehicle flies those paths in open water. Only
  `classic_pipeline` matches the yellow pipe. `/reset_world` always returns the ROV to the
  spawn pose (0, 0, −8 m).

## 11. Surge speed and pipeline waypoints

```mermaid
flowchart LR
  routeFile["route YAML or CSV"] --> follower["waypoint_follower"]
  stateSrc["ground_truth_state, later an estimator"] -->|"/rov/state"| follower
  stateSrc -->|"/rov/state"| ctrl["depth_heading_controller"]
  follower -->|"depth, heading, surge setpoints"| ctrl
  ctrl -->|"/rov/cmd_wrench"| alloc["thrust allocator, unchanged"]
```

The follower never publishes a wrench. One node still owns `/rov/cmd_wrench`, so the surge
loop fills `force.x` inside the existing controller instead of a second publisher.

### Route file

Ordered pipe-centre points in metres. The frame is the Gazebo world: ENU, x east, y north,
z up, surface at z = 0. It describes the pipe, not the ROV path.

```yaml
format: rov_pipeline_route/1
frame_id: world
units: m
pipe_diameter: 0.30
centerline:
  - [-2.0, 0.0, -9.85]
  - [18.0, 0.0, -9.85]
```

`config/routes/classic_pipeline.yaml` is that pipe (the same file exists as CSV). The loader
rejects a missing frame, a non-finite point, a segment shorter than 0.2 m, and any point
outside |x|, |y| ≤ 18 m.

### Inspection path

The camera mount looks 30° down from 0.21 m ahead and 0.03 m above the centre of mass.
With a 2.5 m standoff along the optical axis the centre of mass sits 1.22 m above the pipe
top and the camera looks 2.38 m ahead. The path is the centerline raised by the pipe radius
plus that altitude, shifted back by the look-ahead so the camera, not the vehicle, covers
the pipe from end to end. On the Classic pipe the path runs from x = −4.38 m to x = 15.63 m
at z = −8.48 m (depth 8.48 m). A lateral offset, default 0, stands off to the left of the
pipe direction.

### Guidance

The vehicle cannot sway, so it steers with heading and drives forward.

- Heading: `ψ_d = χ − atan(e / Δ)` with look-ahead `Δ = 2 m`. `e` is positive to the left
  of the current leg.
- Depth: the path depth at the current along-track position.
- Speed: cruise 0.3 m/s, reduced near a gentle corner (0.2 m/s), on a steep slope (so the
  vertical rate stays at or below 0.2 m/s), and near a stop (`u ≤ 0.25 · distance`, but at
  least 0.03 m/s). Above 30° of heading error the speed command is 0.
- A bend of at most 30° is taken without stopping. A sharper bend is a stop, a turn in
  place, then the next leg. The end of the route is the same kind of stop: `DONE` once the
  vehicle is within 0.3 m horizontally, 0.1 m in depth and slower than 0.02 m/s.
- `ABORTED` (speed command 0, depth and heading still held) if the controller is not
  ACTIVE, the state is older than 0.5 s, the cross-track error exceeds 3 m, or a leg times
  out.

`start_mode:=approach` drives to the first path point first. `join_nearest` joins the
nearest leg.

### Interfaces

| Topic or service | Type | Role |
|---|---|---|
| `/rov/state` | `nav_msgs/Odometry` | pose in the route frame, twist in the body frame |
| `/rov/control/depth_setpoint` | `std_msgs/Float64` | m, down |
| `/rov/control/heading_setpoint` | `std_msgs/Float64` | rad, ENU yaw |
| `/rov/control/surge_setpoint` | `std_msgs/Float64` | m/s, body forward; refresh within 0.5 s |
| `/rov/cmd_wrench` | `geometry_msgs/Wrench` | body wrench, controller only |
| `/rov/controller/enable` | `std_srvs/SetBool` | enable holds depth and heading, speed target 0 |
| `/rov/controller/status`, `/rov/controller/debug` | String, Float64MultiArray | mode; labelled debug |
| `/rov/navigation/start`, `/rov/navigation/stop` | `std_srvs/Trigger` | begin or abort a route |
| `/rov/navigation/status`, `/rov/navigation/debug` | String, Float64MultiArray | guidance mode; labelled debug |
| `/rov/navigation/path`, `/rov/navigation/centerline` | `nav_msgs/Path` | latched inspection path and pipe centre |

### W1 smoke result (Gazebo Classic, one run, not the three-repeat suite)

`log/control_tests/smoke_nav/W1_classic_pipeline_smoke.csv`. Approach start on
`classic_pipeline`, finished `DONE`.

| Check | Measured | Limit |
|---|---|---|
| Cross-track RMS / max | 4.3 cm / 10.7 cm | 10 cm / 25 cm |
| Vertical RMS / max | 0.21 cm / 0.94 cm | 5 cm / 10 cm |
| End error / overshoot past the end | 13.9 cm / 0 | 30 cm / 30 cm |
| Drift / speed in the 10 s after DONE | 2.3 cm / 1.7 cm/s | 10 cm / 2 cm/s |
| Inspection time | 71.7 s | 86.7 s (1.3 × the 20 m path at 0.3 m/s) |

A separate manual speed step, 0 to 0.3 m/s, settled in 2.8 s with 0.7 % overshoot, and the
setpoint-silence timeout returned the speed target to 0. T2a with the surge loop enabled and
holding zero speed still passed (overshoot 5.27 %, settling 10.4 s). Those two checks are
not a substitute for the S and R scenarios.

### Acceptance and the separate disable assessment

Pass limits are in `config/test_scenarios.yaml`. A scenario's `criteria` are its acceptance
result. W6b keeps the original stop requirement: forward speed stays below 0.02 m/s within
6 s, the speed at the command is 0.2–0.45 m/s, and navigation ends ABORTED. Disabling the
controller removes thrust instead of braking, so that 6 s result is a failure and is not
reclassified when the safety checks pass.

W6b's `safety` block is a separate assessment. Within 0.5 s of the disable, and for the
rest of the record, the controller wrench is inside |Fx| ≤ 1 N, |Fz| ≤ 1 N and |Mz| ≤ 0.1 N·m,
every `/rov/thrusters/<name>/cmd_thrust` command is inside 0.001 N, the controller is no
longer ACTIVE, and navigation has reached ABORTED. A status that does not begin with
ACTIVE, including IDLE and WAITING, counts as idle. Reverse speed stays at or below 0.02 m/s.
The measured time to zero, the speed at 6 s, and the coast time and distance are recorded
and are not gates. W6a is unchanged: an active stop within 6 s and 1 m.

W4's acceptance gate remains a steady-tracking speed of 0.15–0.45 m/s. The report also
lists `corner.cap_min_speed`, the slowest tracked speed before the final falling command,
and `corner.ramp_speed`, the last tracked sample on that stop. A command held for more than
0.5 s is that tracked speed. A shorter repeat, including each step of the stopping staircase,
stays on the ramp. Those two numbers are not gates.

A clearance figure for the W6b coast applies only to the Classic world
`pipeline_classic.sdf` — pipe diameter 0.30 m, axis from x = −2 m to 18 m at y = 0,
centre z = −9.85 m, seabed at z = −10 m — and to the trajectory of the run it was measured
on. It is not a clearance claim for another world or another path.

`scenario_runner` records surge, the controller wrench, the four thruster commands and the
follower debug, and it can start a route.

```bash
# terminal 1
ros2 launch rov_control navigation_classic.launch.py
# terminal 2, one scenario or the new groups. Do not reuse an old --out directory.
ros2 run rov_control scenario_runner S1_surge_step_0p3 --out ~/underwater_ws/log/control_tests/nav
ros2 run rov_control scenario_runner --list
```

S1–S7 are speed steps, speed changes, a stop, setpoint silence, a 3 N drag disturbance, a
clamped 1 m/s request and a 90° turn at 0.3 m/s. R1 repeats T2a, T3a, T4b, T5a and T7a with
the surge loop switched off. R2 repeats T1, T2a, T3a and T4b with the loop on but no speed
command. W1–W5 are the straight pipe, a 2 m side join, a 90° stop-and-turn, a gentle zigzag
and a sloping pipe. W6 stops the route, or disables the controller, while the vehicle is
moving. One pass is on the order of half an hour of simulation; three repeats are on the
order of 90 minutes. The previous 57-run depth and heading results in
`log/control_tests/results/` are unchanged.
