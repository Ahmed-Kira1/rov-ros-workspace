# rov_thrust_allocator

Turns a body **wrench** command (forces and torques) into the four per-thruster force commands.
It knows nothing about controllers. Anything that publishes `/rov/cmd_wrench` (a keyboard
teleop, a depth controller, a vision node) can drive the ROV through it.

## Interface

| Direction | Topic | Type | Meaning |
|---|---|---|---|
| in | `/rov/cmd_wrench` | `geometry_msgs/msg/Wrench` | Desired body wrench, FLU body frame, about the CoM [N, N m] |
| out | `/rov/thrusters/<name>/cmd_thrust` | `std_msgs/msg/Float64` | Thrust per thruster [N], `<name>` = left, right, front, rear |
| out | `/rov/allocator/achieved_wrench` | `geometry_msgs/msg/Wrench` | The wrench the sent thrusts actually produce |

| Parameter | Default | Meaning |
|---|---|---|
| `vehicle_params_file` | (required; the launch file passes it) | Path to `simple_rov.yaml` |
| `command_timeout` | 0.5 s | No new command for this long: send zero thrust once |
| `unsupported_policy` | `project` | `project`: drop what cannot be produced, execute the rest. `reject`: send zero thrust for the whole command |
| `unsupported_tolerance` | 0.001 | Size of the unproducible part that is ignored silently [N or N m] |

## How the allocation is derived

Nothing is hard-coded. At start-up the node reads every thruster's `position` r (relative
to the CoM) and `axis` d from the vehicle YAML. A thrust t along d at r produces the
force d·t and the torque (r × d)·t. Stacking all thrusters gives the 6 × 4 matrix

\[
w = B\,t,\qquad B = \begin{bmatrix} d_1 & \cdots & d_4 \\ r_1\times d_1 & \cdots & r_4\times d_4 \end{bmatrix}
\]

For the default layout (left/right at y = ±0.18 m pointing forward, front/rear at x = ±0.15 m
pointing up):

```
            left   right  front   rear
force.x  [  1      1      0       0    ]
force.y  [  0      0      0       0    ]
force.z  [  0      0      1       1    ]
torque.x [  0      0      0       0    ]
torque.y [  0      0     -0.15    0.15 ]
torque.z [ -0.18   0.18   0       0    ]
```

The thrusts are the minimum-norm solution \(t = B^{+} w\) (Moore–Penrose pseudo-inverse). The
matrix and the list of achievable axes are printed in the log at start-up.

## Which forces and torques are achievable

| Axis | Status | Produced by |
|---|---|---|
| force.x (surge) | **achievable** | left + right together |
| torque.z (yaw) | **achievable** | left vs right (differential) |
| force.z (heave) | **achievable** | front + rear together |
| torque.y (pitch) | **achievable** | front vs rear (differential) |
| force.y (sway) | **not achievable** | no thruster points sideways |
| torque.x (roll) | **not achievable** | no thruster pair is offset sideways vertically |

Roll and pitch angles are kept small passively, because the centre of buoyancy sits 0.03 m above
the CoM. Pitch torque is available but rarely needed. Sideways motion is impossible with this
layout. A pipeline-following controller must turn and drive forward instead of sliding sideways.

If you change the thruster layout in the YAML, this classification is recomputed automatically.
The four achievable axes are independent of each other: each one can be commanded alone with no
side effect on the others (unit-tested).

## Safety behaviour

| Situation | What the allocator does |
|---|---|
| Command contains sway or roll | `project`: executes the achievable part and logs a warning (every 2 s at most) that names the ignored components. `reject`: sends zero thrust instead |
| A thruster would exceed ±30 N | **All** thrusts are scaled down by the same factor, so the direction of the wrench is kept (e.g. surge + yaw keeps its turning ratio). Logged every 2 s at most |
| NaN or infinite value | Zero thrust, error logged (every 2 s at most) |
| Commands stop arriving | After `command_timeout` it sends zero thrust **once** and then stays silent, so direct thruster commands are not overwritten |

Because of the timeout, publish `/rov/cmd_wrench` continuously (for example at 10 Hz).

The allocator assumes **bidirectional** thrusters (`min_thrust < 0 < max_thrust`) and refuses to
start otherwise. One-directional thrusters would need a constrained solver (quadratic programming),
which is not implemented.

## Tests

```bash
cd ~/underwater_ws && source install/setup.bash
colcon test --packages-select rov_thrust_allocator && colcon test-result --verbose
```

11 unit tests (no simulation needed). The tests check:

- the matrix against values derived by hand;
- the achievable/unachievable classification;
- pure surge, yaw sign, heave and pitch sign;
- that unsupported components are reported but not executed;
- uniform saturation scaling;
- a round trip on 100 random achievable wrenches;
- rejection of NaN/inf input and of one-directional thrusters;
- that the installed `simple_rov.yaml` gives the hand-derived matrix.

The in-simulation checks are listed in `inspection_sim/README.md`.
