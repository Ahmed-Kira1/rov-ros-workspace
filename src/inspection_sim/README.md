# inspection_sim

Milestone 1 foundation for the pipeline-inspection project: a still-water world with a straight
pipeline on a flat seabed, the four-thruster ROV from `rov_description`, its ROS 2 interface and
the thrust allocator from `rov_thrust_allocator`.

**Not included yet (on purpose):** camera, controllers, computer vision, defect detection.
The Tethys reference in `underwater_sim` is separate and unchanged.

## 1. Build (once, and after every change)

```bash
cd ~/underwater_ws
source /opt/ros/humble/setup.bash   # or jazzy for Gazebo Sim / Harmonic
colcon build --packages-select rov_description rov_thrust_allocator rov_gazebo_plugins inspection_sim
source install/setup.bash
```

Run `source ~/underwater_ws/install/setup.bash` in **every new terminal** before using `ros2`.

## 2. Start the simulation

Only one Gazebo simulation should run at a time (WSL has about 7.6 GB of RAM). The launch file
checks this and refuses to start if another `gz sim` (for example Tethys) is running.

```bash
# Terminal 1: with the Gazebo window
ros2 launch inspection_sim sim.launch.py

# or headless (no window, lighter)
ros2 launch inspection_sim sim.launch.py gui:=false
```

The ROV appears 8 m deep and, with no thrust, **rises slowly (0.14 m/s) and floats**. This is
intended: it is slightly positively buoyant.

Stop with **Ctrl+C** in Terminal 1. If you stopped it some other way, check that nothing is left:
`pgrep -af "gz sim"` should print nothing.

Launch arguments:

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | `false` = headless server |
| `allocator` | `true` | start the thrust allocator (`/rov/cmd_wrench`) |
| `environment_file` | `config/environment.yaml` | world parameters |
| `vehicle_params_file` | `rov_description/config/simple_rov.yaml` | vehicle parameters |
| `x y z R P Y` | `0 0 -8 0 0 0` | spawn pose [m, rad] |

## 3. Drive the ROV (Terminal 2)

There are two ways to command it. Use **one of them at a time**.

**A. Wrench through the allocator** (recommended). Publish continuously, because the allocator
sends zero thrust if commands stop for 0.5 s:

```bash
# Hold depth (cancels the 1.96 N net buoyancy) and turn left slowly
ros2 topic pub -r 10 /rov/cmd_wrench geometry_msgs/msg/Wrench "{force: {z: -1.96}, torque: {z: 0.3}}"
```

**B. Individual thrusters** (start with `allocator:=false`). Each value is a force in newtons
(±30 N). The Gazebo thruster **keeps the last value until you send a new one**, so always send 0
to stop:

```bash
ros2 topic pub --once /rov/thrusters/left/cmd_thrust  std_msgs/msg/Float64 "{data: 2.0}"
ros2 topic pub --once /rov/thrusters/right/cmd_thrust std_msgs/msg/Float64 "{data: -2.0}"
```

**Watch the state** (prints once per simulated second for 20 s):

```bash
ros2 run inspection_sim odom_logger.py 20 1
```

**Teleport the ROV** (useful between tests; velocity is not reset):

```bash
gz service -s /world/pipeline_baseline/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean \
  --timeout 2000 --req 'name: "rov", position: {x: 0, y: 0, z: -5}, orientation: {w: 1}'
```

## 4. Interface reference

| Topic (ROS 2) | Type | Direction | Notes |
|---|---|---|---|
| `/rov/cmd_wrench` | `geometry_msgs/msg/Wrench` | in | body FLU, about the CoM; see `rov_thrust_allocator/README.md` |
| `/rov/thrusters/{left,right,front,rear}/cmd_thrust` | `std_msgs/msg/Float64` | in | newtons, clamped to ±30 |
| `/rov/allocator/achieved_wrench` | `geometry_msgs/msg/Wrench` | out | what the allocator actually sent |
| `/rov/odometry/ground_truth` | `nav_msgs/msg/Odometry` | out | 50 Hz, world frame pose, **body-frame** velocities. Perfect (no noise); use only for evaluation and debugging, not as a real sensor |
| `/rov/imu` | `sensor_msgs/msg/Imu` | out | 100 Hz, frame `rov/base_link`. At rest it reads +9.8 m/s² on z (specific force) |
| `/clock` | `rosgraph_msgs/msg/Clock` | out | simulation time |

Gazebo-only topic: `/ocean_current` (`gz.msgs.Vector3d`, m/s, world frame) changes the water
current while the simulation runs:

```bash
gz topic -t /ocean_current -m gz.msgs.Vector3d -p 'x: 0.2'
```

**Bridge configuration is generated, not a static file.** The launch file builds the
`ros_gz_bridge` config from the thruster list in the vehicle YAML, so adding or renaming a
thruster needs no second edit. The generated world, vehicle SDF and `bridge.yaml` are written to
a temporary folder; its path is printed at start-up (`Generated world, vehicle and bridge files in ...`).

## 5. Parameters you can change without code

`config/environment.yaml`:

| Key | Default | Effect |
|---|---|---|
| `water_density` | 1000.0 | buoyancy and thruster fluid density (use 1025 for sea water) |
| `surface_z`, `seabed_z` | 0.0, −10.0 | water surface height and seabed depth |
| `current` | `[0, 0, 0]` | steady current at start-up [m/s, world frame] |
| `scene_ambient`, `scene_background` | blue-green | colour of the scene (no effect on physics) |
| `physics_step` | 0.001 | physics step [s] |

Vehicle parameters: see `rov_description/README.md`.

## 6. Checks that were run (C0 to C10)

All values below were measured in this workspace, one simulation at a time, headless, with
`odom_logger.py`, `ros2 topic hz` and `gz topic`. Predictions are hand calculations from the YAML.

| Check | What was tested | Predicted | Measured | Result |
|---|---|---|---|---|
| C0 | Tethys files unchanged (sha256 of 15 files); Tethys launches alone, odometry rate, moves at −10 N | unchanged, 50 Hz | 15/15 identical, 0 errors, 49.99 Hz, 0.66 m/s after 10 s | pass |
| C1 | `colcon build` of the 3 packages; allocator unit tests (thruster geometry → matrix); generated vehicle and world SDF pass `gz sdf -k` | hand-derived B | build OK, 11/11 tests pass, both SDFs "Valid." | pass |
| C2 | World + ROV load without errors; 3 models; 4 thrusters listening; guard refuses a 2nd sim | no `[Err]` | no `[Err]` (one harmless `gz_frame_id` warning); models seabed, pipeline, rov; the 4 `cmd_thrust` topics exist in `gz topic -l` (the plugin's "listening" message is not printed at verbosity 3); guard refused | pass |
| C3 | All interface topics exist, correct types, each thruster topic has 1 publisher and 1 subscriber; each layer drives the ROV from `ros2 topic pub` alone | – | as listed in section 4; the direct-thruster tests in C5 ran with the allocator idle | pass |
| C4a | Free ascent terminal speed | 0.141 m/s | 0.1411 m/s | pass |
| C4b | Floating CoM height at the surface | −0.128 m | oscillates −0.124 … −0.140 m | pass (lightly damped, see limitations) |
| C4c | Roll 0.2 rad released: period, time to stay below 0.02 rad | 1.32 s, 2.8 s | ≈1.32 s, 2.76 s (damping ratio ≈0.18 vs 0.17) | pass |
| C4d | Heave added mass (initial IMU reading on release) | 9.845 m/s² (9.882 without added mass) | 9.845 | pass |
| C5a | Yaw, left +2 N / right −2 N | −1.149 rad/s | −1.149 | pass |
| C5b | Heave up, +5 N each vertical | 0.398 m/s | 0.3978 | pass |
| C5c | Heave down, −10 N each vertical | 0.497 m/s | 0.4969 | pass |
| C5d | Surge, +5 N each horizontal, default model | 0.490 m/s straight | steady **turn** −0.74 rad/s, 0.22 m/s forward | **fails as specified**: real directional instability, see limitation 1 |
| C5e | Surge with test variant `yy = xx` (via allocator `force.x = 10`) | 0.4896 m/s straight | 0.4889 m/s, heading constant | pass |
| C5f | Reversed commands (variant, via allocator): `force.x = −10`, `torque.z = +0.72` | −0.4896 m/s, +1.149 rad/s | −0.4885, +1.1494 | pass |
| C5g | Pitch: `torque.y = +0.3` against the buoyancy righting moment (7.06 N m/rad) | +0.0425 rad (nose down) | +0.0419 | pass |
| C6 | Allocator in sim: yaw+hold → thrusts; saturation; unsupported; NaN; timeout | +2/−2/−0.98/−0.98; 30/30 N, 60 N achieved; zero; zero; zero once | all as predicted; warnings throttled to 1 per 2 s | pass |
| C7 | Odometry and IMU rate; IMU yaw rate vs odometry | 50 Hz, 100 Hz | 49.96 Hz, 99.92 Hz; equal to 4 decimals | pass |
| C8a | Heavier variant (body 24.2 kg) sinks | 0.213 m/s | 0.212 m/s (still approaching after 8 s) | pass |
| C8b | `/ocean_current` x = 0.2 carries the ROV | → 0.2 m/s | variant: 0.198 m/s, no turn. Default: ≈0.19 m/s **but turns broadside** | pass for the current hook; see limitation 2 |
| C9 | One gz process tree, RTF, server memory | RTF ≥ 0.95, < 1.5 GB | 1 tree, RTF 1.00, 164 MB (bridge 54 MB, allocator 73 MB) | pass |
| C10 | READMEs for the three packages | – | written | done |

**Not verified:** the GUI was not used for these checks (only headless). The pipeline and seabed
were checked as loaded models, but no collision with them was tested.

**Small unexplained residual:** with exactly the calculated hold force (`force.z` = net buoyancy)
the vehicle still drifts vertically by about 1 cm/s, which corresponds to about 0.06 N out of 235 N
of buoyancy. It does not affect the checks above, and a depth controller will remove it.

## 7. Known physics limitations

1. **Forward motion is directionally unstable** (finless box with sway added mass > surge added
   mass). Equal thrust on both horizontal thrusters does not give a straight line. A human pilot or
   a later yaw/heading controller has to correct it. This is real behaviour for such a vehicle, but
   how strong it is depends on the added-mass and yaw-drag estimates.
2. **Added mass ignores the water current.** DART uses velocity relative to the ground for
   added-mass forces, while drag uses velocity relative to the water. In a current this creates an
   unphysical turning moment. Use small currents, or equal `xx`/`yy` added mass, for current studies.
3. **Surface bobbing is almost undamped** (no wave radiation). It is only a few millimetres.
4. Thrust is ideal: no spin-up delay, no dead band, same thrust forwards and backwards.
5. The odometry is perfect ground truth. Realistic sensors (DVL, depth/pressure, noisy IMU)
   are future work. The IMU noise can already be switched on in the vehicle YAML.

## 8. What comes next, and how hard it is

| Extension | Difficulty | How |
|---|---|---|
| Steady current | easy | `current` in `environment.yaml` or `/ocean_current` at runtime (already works; see limitation 2) |
| Current that varies with position or time | medium | Hydrodynamics plugin `lookup_current_*` CSV tables; time-varying needs a small node publishing `/ocean_current` |
| Forward camera | easy–medium | `camera` sensor on `camera_mount` + `ros_gz_image` bridge; GPU rendering in WSL is slow (software rendering) |
| Reduced visibility (murky water) | medium–hard | Gazebo's renderer has no underwater fog. Options: darker scene colours, a fog shader, or image post-processing in ROS |
| Keyboard / joystick remote control | easy | publish `/rov/cmd_wrench` from `teleop_twist_keyboard`-style node |
| Depth and heading controller (sensor feedback) | medium | PID on z and yaw that publishes `/rov/cmd_wrench` |
| Vision-guided pipeline following | hard | camera + detection + controller; separate milestone |
| Real thruster curves / dynamics | medium | replace ideal thrust with a lookup in a small node before the thruster topics |
| Turbulence | hard | Gazebo has no turbulence model. Only crude approximations are possible: random disturbance forces or a noisy current. Real turbulence needs CFD, which is outside Gazebo |
| Defect detection | hard | separate phase, after the camera and pipeline following work |

## 9. Gazebo Classic 11 (four-thruster plugin)

Classic uses the same vehicle YAML and thrust allocator. Forces are applied by
`rov_gazebo_plugins` (`librov_thruster_plugin.so`), not by `libgazebo_ros_force.so`
and not by the Harmonic thruster system.

```bash
# Terminal 1 (headless is lighter on WSL)
ros2 launch inspection_sim sim_classic.launch.py gui:=false

# Direct thrusters (allocator off)
ros2 launch inspection_sim sim_classic.launch.py gui:=false allocator:=false
```

| Argument | Default | Meaning |
|---|---|---|
| `gui` | `true` | `false` = gzserver only |
| `allocator` | `true` | start `/rov/cmd_wrench` → per-thruster Float64 |
| `vehicle_params_file` | `rov_description/config/simple_rov.yaml` | shared with Harmonic |

**Classic buoyancy is near-neutral** (volume = mass/ρ; no free ascent like Harmonic’s +1.96 N).
**Linear + quadratic damping** comes from `rov_gazebo_plugins` (`librov_hydrodynamics_plugin.so`)
using the same `body.damping` coefficients as Harmonic. **Added mass is not applied on Classic
yet** (dry mass only at t=0+; Ma is a later milestone—do not double-count with inflated inertia).

With damping, constant thrust reaches a **terminal speed**. Example: allocator `force.x = 10` N →
\(u_\infty \approx 0.49\) m/s from \(10 = 5u + 31.5 u^2\). Heave `force.z = 10` → \(w_\infty \approx 0.35\) m/s.

Quick checks (with `odom_logger` or `ros2 topic echo /rov/odometry/ground_truth`):

| Test | Command | Expected |
|---|---|---|
| Surge terminal | allocator `force.x=10` until steady | \(u \approx 0.49\) m/s (±10%) |
| Coast | zero wrench after surge | speed decays (not constant) |
| Early accel | first ~0.5 s of `force.x=10` | \(a_x \approx 10/23.8\) (±15%; no Ma) |
| Heave terminal | `force.z=10` | \(w \approx 0.35\) m/s (±15%) |
| Yaw | `torque.z=+0.72` | positive yaw rate, settles with N-damping |
| Direct thrusters | `left`=`right`=+5 N | same surge terminal as `force.x=10` |
| Timeout / clamp | stop pubs / cmd 100 N | ax→0 after ≤0.5 s; clamp to ±30 N |

Always stop commands with `timeout N ros2 topic pub ...` or publish `0` / empty wrench.

Do not run Classic and Harmonic (`gz sim`) at the same time on this WSL host.

## Files

| Path | Content |
|---|---|
| `config/environment.yaml` | world parameters |
| `worlds/pipeline_baseline.sdf.xacro` | world: physics, buoyancy, IMU system, scene, seabed, pipeline |
| `worlds/pipeline_classic.sdf` | Gazebo Classic 11 world (seabed + pipeline) |
| `models/seabed_flat/`, `models/pipeline_straight/` | static 40 × 40 m seabed (top surface at its origin), 20 m long, 0.30 m diameter pipeline along x |
| `launch/sim.launch.py` | Harmonic: single-sim guard, file generation, Gazebo, spawn, bridge, allocator |
| `launch/sim_classic.launch.py` | Classic: world, spawn, thruster plugin SDF, optional allocator |
| `scripts/odom_logger.py` | prints odometry + IMU once per simulated period |
