# rov_gazebo_plugins

Gazebo Classic 11 ModelPlugins for the pipeline-inspection ROV.

This package is **Classic-only**. Gazebo Sim (Harmonic) continues to use
`gz-sim-thruster-system` and `gz-sim-hydrodynamics-system` via `rov_description`.

## RovThrusterPlugin

Applies per-thruster forces (newtons) on `base_link` from ROS 2 topics:

| Topic | Type | Meaning |
|---|---|---|
| `/{model}/thrusters/{name}/cmd_thrust` | `std_msgs/msg/Float64` | thrust [N], clamped to YAML limits |

Each physics step applies the body wrench of thruster *i* on `base_link` only:

- `AddRelativeForce(axis * t)`
- `AddRelativeTorque(position × (axis * t))`

| SDF parameter | Default | Meaning |
|---|---|---|
| `body_link` | `base_link` | link that receives all thruster forces |
| `command_timeout` | `0.5` | seconds without a new message → that thruster goes to 0 |
| `thruster/name,position,axis,min_thrust,max_thrust` | (required) | geometry and limits from YAML |

## RovHydrodynamicsPlugin

6-DOF **linear + quadratic damping** (Fossen diagonal), still water (`ν_r = ν`):

\[
X = X_u u + X_{u|u|} u|u|
\quad\text{(and likewise for } Y,Z,K,M,N\text{)}
\]

Coefficients use the same SDF/YAML keys as Harmonic (`xU`, `xUabsU`, … `nRabsR`)
and are embedded from `simple_rov.yaml` by `simple_rov_classic.sdf.xacro`.

Applied each step with `AddRelativeForce` / `AddRelativeTorque` on `body_link`.

**Added mass is not applied** by this plugin. Classic ODE has no DART
`<fluid_added_mass>`. A future plugin may apply Ma/Coriolis wrenches from YAML
`added_mass` while leaving dry `<mass>` / `<inertia>` unchanged. Do **not** both
inflate link inertia and apply −Ma ν̇ as an external force.

| SDF parameter | Meaning |
|---|---|
| `body_link` | link that receives the damping wrench (default `base_link`) |
| `xU` … `nRabsR` | 12 damping coefficients (negative), from YAML |

Quadratic translational coeffs assume ρ ≈ 1000 kg/m³. If `water_density` changes,
rescale those YAML terms (no auto-rescale in the plugin).

## Build

```bash
cd ~/underwater_ws
source /opt/ros/humble/setup.bash
colcon build --packages-select rov_gazebo_plugins
source install/setup.bash
echo "$GAZEBO_PLUGIN_PATH"   # should include .../install/rov_gazebo_plugins/lib
```

Requires the already-installed Humble Gazebo packages (`ros-humble-gazebo-ros`,
`ros-humble-gazebo-dev`, Gazebo 11). No extra apt packages.

## Classic buoyancy vs Harmonic

Classic `libBuoyancyPlugin` uses volume = mass/ρ on every link → **near-neutral**
buoyancy (stays at spawn depth). Harmonic uses the geometric hull volume and is
slightly positively buoyant (+1.96 N). Do not expect free ascent on Classic.
