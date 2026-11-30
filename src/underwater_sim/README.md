# underwater_sim

Local, self-contained copy of the official Gazebo Harmonic `auv_controls.sdf`
example (MBARI Tethys LRAUV), launched from ROS 2 Jazzy with a `ros_gz_bridge`.

The vehicle physics are the official ones, unchanged: Buoyancy, Hydrodynamics,
Thruster, LiftDrag and JointPositionController plugins with the upstream
parameters. Compared with `auv_controls.sdf`, the world in `worlds/tethys_auv.sdf`
has only two changes:

1. The model is loaded from `model://mbari_tethys` (bundled in this package)
   instead of Gazebo Fuel, so no network access is needed.
2. An `OdometryPublisher` (`<dimensions>3</dimensions>`) is added so position,
   depth and velocity can be measured.

No controller is included yet.

## Layout

```
underwater_sim/
  config/bridge.yaml          ROS <-> Gazebo topic bridge
  env-hooks/                  adds models/ to GZ_SIM_RESOURCE_PATH on sourcing
  launch/tethys_sim.launch.py Gazebo + bridge
  models/mbari_tethys/        Tethys model (only the files model.sdf references)
  worlds/tethys_auv.sdf       local copy of auv_controls.sdf
```

## Setup and build

Requires Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic (the `ros-jazzy-gz-*-vendor`
packages) and `ros-jazzy-ros-gz`.

```bash
cd ~/underwater_ws
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
```

Source `install/setup.bash` in every new terminal you use below.

## Launch

```bash
# With the Gazebo GUI
ros2 launch underwater_sim tethys_sim.launch.py

# Headless (server only); recommended for measurements on WSL
ros2 launch underwater_sim tethys_sim.launch.py gui:=false
```

Launch arguments: `gui` (default `true`), `bridge` (default `true`),
`world` (path to an SDF world), `verbosity` (Gazebo 0-4, default `3`).
The simulation starts running immediately (`-r`).

## Inspect topics

```bash
gz topic -l                      # Gazebo side
ros2 topic list -t               # ROS side (via the bridge)
gz topic -i -t /model/tethys/odometry
```

| Purpose | Gazebo topic (`gz.msgs`) | ROS topic (`msg` type) |
|---|---|---|
| Thrust command, newtons | `/model/tethys/joint/propeller_joint/cmd_thrust` (`Double`) | same name (`std_msgs/msg/Float64`) |
| Rudder (vertical fins), rad | `/model/tethys/joint/vertical_fins_joint/0/cmd_pos` (`Double`) | `/model/tethys/joint/vertical_fins_joint/cmd_pos` (`std_msgs/msg/Float64`) |
| Elevator (horizontal fins), rad | `/model/tethys/joint/horizontal_fins_joint/0/cmd_pos` (`Double`) | `/model/tethys/joint/horizontal_fins_joint/cmd_pos` (`std_msgs/msg/Float64`) |
| Odometry, 50 Hz | `/model/tethys/odometry` (`Odometry`) | same name (`nav_msgs/msg/Odometry`) |
| Sim clock | `/clock` (`Clock`) | `/clock` (`rosgraph_msgs/msg/Clock`) |

The ROS fin topics drop the `/0/` token because ROS 2 topic names cannot have a
token that starts with a digit. Fin angles are limited by the model to
+/-0.2618 rad.

## Command the vehicle

The thruster keeps the last command until a new one arrives.

```bash
# Forward (nose first): NEGATIVE thrust
ros2 topic pub --once /model/tethys/joint/propeller_joint/cmd_thrust std_msgs/msg/Float64 "{data: -10.0}"

# Stop thrusting
ros2 topic pub --once /model/tethys/joint/propeller_joint/cmd_thrust std_msgs/msg/Float64 "{data: 0.0}"

# Rudder
ros2 topic pub --once /model/tethys/joint/vertical_fins_joint/cmd_pos std_msgs/msg/Float64 "{data: -0.17}"
```

Equivalent Gazebo-only commands (no bridge needed):

```bash
gz topic -t /model/tethys/joint/propeller_joint/cmd_thrust -m gz.msgs.Double -p 'data: -10'
gz topic -t /model/tethys/joint/vertical_fins_joint/0/cmd_pos -m gz.msgs.Double -p 'data: -0.17'
```

## Observe the motion

```bash
ros2 topic echo /model/tethys/odometry --field pose.pose.position
ros2 topic echo /model/tethys/odometry --field twist.twist
gz topic -e -t /model/tethys/odometry -n 1
```

- `pose` is the world pose. The vehicle spawns at (0, 0, 1) with 90 deg yaw.
- `twist` is in the body frame. The body +x axis points toward the **tail**
  (propeller), so forward motion shows as a **negative** `twist.linear.x`.
  With the 90 deg spawn yaw, forward motion moves the vehicle along world -y.

Reference values measured headless with this package (Gazebo 8.15.0):

| Check | Expected | Observed |
|---|---|---|
| No command, 30+ s | depth constant (neutral buoyancy) | z = 1.0000 m, velocity 0 |
| `-10` N steady speed | sqrt(10 / 6.2282) = 1.267 m/s | -1.262 m/s after 60 s, -1.267 m/s later |
| Coast from 1.205 m/s, 20 s | 1.205 / (1 + 6.2282 * 1.205 * 20 / 153.23) = 0.609 m/s | 0.609 m/s |

## Known behaviour: no fin authority when moving forward

With the official parameters, the fins produce **no lift while the vehicle moves
nose-first** (negative thrust). The LiftDrag system in Gazebo Sim 8 skips the
force when the flow comes from behind its `<forward>` vector
(`if (forwardI.Dot(vel) <= 0.0) return;`), and the official config sets
`<forward>1 0 0</forward>`, which is the tail direction. Observed:

- `-10` N plus `-0.17` rad rudder: yaw rate 0 (also in the unmodified official
  `auv_controls.sdf`).
- `+10` N (tail first) plus `-0.17` rad rudder: steady turn, yaw rate about -0.074 rad/s.

This package intentionally keeps the official values. Fixing it (for example
`<forward>-1 0 0</forward>` on both fins) changes the vehicle physics and should be
done as a separate, validated step.

## Troubleshooting

- **`Unable to find uri[model://mbari_tethys]`**: `install/setup.bash` was not
  sourced, or the package was not built. Check
  `echo $GZ_SIM_RESOURCE_PATH` contains `.../share/underwater_sim/models`.
  `gz sdf -k` does not read that variable; use
  `SDF_PATH=$GZ_SIM_RESOURCE_PATH gz sdf -k <world>`.
- **GUI slow, high CPU**: on WSL this setup renders with `llvmpipe` (CPU software
  rendering; see `GL_RENDERER` in `~/.gz/rendering/ogre2.log`). The GUI used about
  3.7 CPU cores while the real-time factor fluctuated around 1.0. Use
  `gui:=false` for measurements. The headless server ran at real-time factor 1.00.
- **No ROS topics**: check that the bridge is running (`ros2 node list` shows
  `/tethys_bridge`) and that both terminals use the same `ROS_DOMAIN_ID`.
- **Warnings `Gazebo does not support Ogre material scripts`**: harmless; the
  model's PBR textures are used instead.
- **`process has died ... exit code -2` with a Ruby traceback on Ctrl+C**: normal
  shutdown of the `gz` launcher. Closing Gazebo also stops the bridge.
- **Physics engine**: the world says `type="ode"`, but Gazebo Sim loads its
  default DART engine (`gz-physics-dartsim-plugin`). This matches the upstream
  example.

## Attribution

`models/mbari_tethys` is the "MBARI Tethys LRAUV" model by accurrent / Open Robotics
(author Mabel Zhang), version 3 from Gazebo Fuel
(<https://app.gazebosim.org/accurrent/fuel/models/MBARI%20Tethys%20LRAUV>), licensed
under [CC BY 4.0](http://creativecommons.org/licenses/by/4.0/). Only the files
referenced by `model.sdf` are included. `model.sdf` and the assets are unmodified
(`gz fuel download` reformats the XML whitespace only).
`worlds/tethys_auv.sdf` is derived from `auv_controls.sdf` in gz-sim (Apache-2.0).
