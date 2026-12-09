# rov_description

Simulation model of a simple, finless, four-thruster ROV for Gazebo Harmonic.

- Body: one box, 0.40 m long, 0.30 m wide, 0.20 m high (orange, black marker at the bow).
- Thrusters: two horizontal (`left`, `right`) for surge and yaw, two vertical
  (`front`, `rear`) for heave and pitch. There are no fins and no controller.
- State sensors: ground-truth odometry (50 Hz) and an IMU (100 Hz, noise off by default).
- Mount frames `camera_mount` and `payload_mount` are defined for payloads.
  The Classic model places one inspection camera on `camera_mount` (640×480, 10 Hz,
  60° horizontal field of view, looking along the mount +X at the existing 30°
  nose-down pitch). It publishes `/rov/camera/image_raw` and `/rov/camera/camera_info`.
  The Harmonic model still has the mount frame only.

The model is generated with xacro from **one parameter file**,
[`config/simple_rov.yaml`](config/simple_rov.yaml). The same file is read by
`rov_thrust_allocator`, so geometry changes reach the simulation and the allocator together.
To try a different design, copy the YAML, edit it and pass it to the launch file:

```bash
ros2 launch inspection_sim sim.launch.py vehicle_params_file:=/path/to/my_rov.yaml
```

## Files

| File | Content |
|---|---|
| `config/simple_rov.yaml` | All physical parameters (mass, size, added mass, damping, thrusters, sensors, mounts) |
| `xacro/simple_rov.sdf.xacro` | Top-level model; loads the YAML, emits the mount frames |
| `xacro/macros/body.xacro` | Body link (inertia, added mass, buoyancy/collision box, visuals) and Hydrodynamics plugin |
| `xacro/macros/thruster.xacro` | Propeller link, revolute joint and Thruster plugin, one per YAML entry |
| `xacro/macros/state_sensors.xacro` | Odometry publisher and IMU sensor |

Generate and check the SDF by hand (optional, the launch file does this automatically):

```bash
source ~/underwater_ws/install/setup.bash
xacro $(ros2 pkg prefix rov_description)/share/rov_description/xacro/simple_rov.sdf.xacro -o /tmp/rov.sdf
gz sdf -k /tmp/rov.sdf     # prints "Valid."
```

## Frames and conventions

- `base_link` origin is the **centre of mass (CoM)**. All thruster positions are relative to it.
- Body frame is **FLU**: x forward, y left, z up. World frame: z up, water surface at z = 0.
- Positive yaw (torque.z) turns the nose to the left (counter-clockwise seen from above).
- Positive pitch (torque.y) pushes the nose **down**.

## Where the numbers come from

All values are **placeholder estimates** for a generic small ROV, not measurements of a real vehicle.
Replace them when the SolidWorks model exists (mass, CoM, inertia) and when tank tests or CFD give
drag and added-mass values.

| Quantity | Value | Derivation |
|---|---|---|
| Displaced volume | 0.024 m³ | 0.40 × 0.30 × 0.20 box (the collision box is also the buoyancy volume) |
| Buoyancy | 235.2 N | 0.024 m³ × 1000 kg/m³ × 9.8 m/s² (Gazebo's default gravity is 9.8, not 9.81) |
| Total mass | 23.8 kg | body 23.6 kg + 4 propellers × 0.05 kg |
| Net buoyancy | +1.96 N (floats) | 235.2 − 23.8 × 9.8. Slightly positive so the vehicle surfaces if thrust is lost |
| Body inertia | ixx 0.2557, iyy 0.3933, izz 0.4917 kg m² | solid box: m/12·(b²+c²) etc. |
| CoM | at `base_link` origin | propeller masses are placed symmetrically, so they do not move the CoM |
| Centre of buoyancy | 0.03 m above the CoM (`cob_above_com`) | the buoyancy box is raised; this gives passive roll/pitch stability |
| Quadratic drag | xUabsU −31.5, yVabsV −42, zWabsW −63 | −½·ρ·Cd·A with Cd = 1.05 and A = frontal face area (0.06, 0.08, 0.12 m²) |
| Rotational drag | kPabsP −0.064, mQabsQ −0.134, nRabsR −0.11 | same Cd integrated over the box faces |
| Linear drag | −5 N/(m/s), −0.5 N m/(rad/s) | placeholders so motion decays at very low speed |
| Added mass | xx 5, yy 12, zz 20 kg; pp 0.05, qq 0.08, rr 0.06 kg m² | rough estimates (larger for the larger faces) |
| Thrust limits | ±30 N per thruster | placeholder for a small commercial thruster |

### How each effect is simulated (official Gazebo systems only)

| Effect | Implemented by |
|---|---|
| Gravity, rigid-body dynamics | Gazebo physics (DART) |
| Buoyancy | world plugin `gz-sim-buoyancy-system` (graded: water below z = 0, air above) |
| Added mass | SDFormat `<fluid_added_mass>` on `base_link`, solved by DART (the Hydrodynamics plugin's own added mass is disabled) |
| Drag | `gz-sim-hydrodynamics-system` (linear + quadratic, drag uses velocity relative to the water current) |
| Thrust | `gz-sim-thruster-system`, one per thruster, `velocity_control` on |
| Odometry | `gz-sim-odometry-publisher-system`, 3D |
| IMU | `gz-sim-imu-system` (world) + `imu` sensor in `base_link` |

**Thruster model:** the Thruster plugin applies the commanded force (newtons) along the joint axis
at the propeller position, clamped to `[min_thrust, max_thrust]`. `propeller_diameter` and
`thrust_coefficient` only set how fast the propeller visual spins. They do not change the force.
Thruster dynamics (spin-up delay, dead band, asymmetric forward/reverse thrust) are not modelled.
The plugin **keeps the last command forever**. It has no timeout of its own.

## Physics that was checked in simulation

See `inspection_sim/README.md` for the full table. In short, free ascent, floating height, roll
stability, surge/yaw/heave terminal speeds and sinking with added mass all match hand
calculations within 1–2 %.

## Known model limitations (measured, not guessed)

1. **The finless box is directionally unstable in forward motion.** Because sway added mass
   (12 kg) is larger than surge added mass (5 kg), forward motion with a small heading error
   creates a "Munk moment" that turns the vehicle broadside. With equal forward thrust
   (10 N total) the simulated ROV settles into a steady turn of about 0.74 rad/s instead of
   going straight. This is real physics for a finless body (it is why torpedoes have fins), and
   the measured turn matches the Munk moment calculation. Consequence: **straight-line
   driving needs heading feedback** (a pilot or a later yaw controller). A test variant with
   `yy: 5.0` went straight at the predicted 0.489 m/s, which isolates the cause.
2. **Added mass and water currents are not consistent.** DART applies added-mass effects
   using velocity relative to the ground, while drag uses velocity relative to the water. In
   a current the vehicle therefore feels a Munk moment that should not exist. In the 0.2 m/s
   current test the default ROV slowly turned broadside. Keep currents small, or set `yy`
   equal to `xx` for current studies, until this is addressed.
3. **Bobbing at the surface is hardly damped** (damping ratio about 1 %), because surface waves
   that would radiate energy are not modelled. The floating ROV oscillates by a few millimetres
   for a long time.
4. No thruster-to-hull interaction, no tether, no wall/ground effects, no turbulence.
