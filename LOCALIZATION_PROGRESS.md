# Localization progress checkpoint

Updated 2026-12-01 03:26 EET on `feat/sensor-localization`.
Nothing was committed, pushed, or merged. Gazebo was not started in this increment. The controller, allocator, physics, waypoint follower, depth-rate spectral density, freshness limits, and the 10 mm hold limit were not changed. Existing simulation logs were left in place.

## Where the work lives

- Repository: `/home/ziad/rov-ros-workspace`
- Branch: `feat/sensor-localization`
- Package: `src/rov_localization/` (editable install; `build/rov_localization` is hard-linked to this source)
- Official Humble debs stay at `/home/ziad/.local/opt/ros-humble-user`. There is no top-level `setup.bash` there. Do not apt-install these packages again.
- Robot runs use `ROS_DOMAIN_ID=42`. Unit tests use `ROS_DOMAIN_ID=73`.

Resume environment:

```bash
source /opt/ros/humble/setup.bash
source /home/ziad/rov-ros-workspace/install/setup.bash
export AMENT_PREFIX_PATH=/home/ziad/.local/opt/ros-humble-user/opt/ros/humble:$AMENT_PREFIX_PATH
export LD_LIBRARY_PATH=/home/ziad/.local/opt/ros-humble-user/opt/ros/humble/lib:/home/ziad/.local/opt/ros-humble-user/usr/lib/x86_64-linux-gnu:${LD_LIBRARY_PATH:-}
```

Gazebo-free tests, from the workspace:

```bash
PYTHONPATH="/home/ziad/rov-ros-workspace/src/rov_localization:${PYTHONPATH}" \
  ROS_DOMAIN_ID=73 python3 -m pytest src/rov_localization/test -q
```

## Completed localization components

- Simulated IMU, pressure, and magnetometer, with a fixed noise seed and `consume_after_stamp` so noise starts at a chosen simulation time.
- Depth calibration, magnetic gate, dual Madgwick (6-axis and 9-axis), yaw recovery, and EKF odometry for evaluation.
- Operational state on `/rov/localization/state`. Vertical rate is `DepthRateFilter` on `/rov/sensors/depth_pose` (`q = 0.01` m²/s³, still a hypothesis). Orientation and gyro come from `/rov/sensors/imu_orientation` only within 0.05 s of the depth stamp. The EKF pose is not the controller measurement.
- Health gate: IMU 0.05 s, pressure 0.15 s, recovery 0.50 s. Magnetometer loss is `HEADING_COASTING` and does not stop depth.
- Repeatability harness in `log/localization_holdref_20261201/run_holdref.py`. The hold setpoint is the mean of filtered depth over a predeclared 1.0 s window (minimum 40 samples), latched before scoring. Scoring starts at the first `ACTIVE` status.

## Latest tests

- 2026-12-01 03:26 EET: `pytest src/rov_localization/test` — **70 passed** in 5.53 s. No Gazebo.
- Hold-reference Gazebo runs, preserved in `log/localization_holdref_20261201/` (finished 02:58 EET):

| Run | Seed | Result | Hold | Overshoot | Settling | SSE |
|---|---|---|---|---|---|---|
| depth | 1 | PASS | 8.3 mm | 6.79% | 2.60 s | −0.70 cm |
| depth | 2 | FAIL | 10.2 mm | 5.01% | 2.50 s | −0.65 cm |
| depth | 3 | PASS | 9.4 mm | 5.28% | 2.50 s | −0.76 cm |
| IMU dropout | 1 | PASS | 7.5 mm pre-dropout | — | — | — |

Limits were hold 10 mm, overshoot 10%, settling 15 s, steady-state error 2 cm. The seed-2 failure is kept, including `run_02_depth_seed2_nodeinfo_miss` from the discovery retry.

## Confirmed bugs and corrections

- Startup hold setpoint was one filtered-depth sample. The harness now latches the 1.0 s mean. First hold errors on the three depth runs were 2.6 mm, 6.8 mm, and 2.3 mm. Ground truth was motionless at 8.000 m before enable.
- An `IDLE` sample at the activation timestamp was scored as an active-phase fault. Scoring now starts at the first `ACTIVE` sample. A later `FAULT` still fails the run.
- Humble's single-threaded executor runs timers before subscriptions. On a 0.10 s `/clock` step the health timer could see an IMU age of 0.055–0.08 s and start the 0.50 s withhold before the sample already queued for that clock was noted. Reproduced in `run_04_imu_dropout_seed1/health.csv` at simulation time 11.3 s (imu 0.055 s, pressure 0.075 s, recover 0.500 s; the next sample at the same clock was fresh and stayed withheld until 11.8 s). The controller was still `IDLE` there. The same ordering latches a controller fault once the vehicle is active, because 0.50 s exceeds the 0.25 s state timeout.
- Correction, in `health.py` and `operational_state_node.py`: the first stale evaluation still withholds immediately. If a measurement noted for that same clock reading then passes the existing 0.05 s and 0.15 s limits, the withhold is reversed and the previous recovery progress is restored. A missing sample is not reversed. No freshness number and no recovery interval changed. There is no added grace period.
- Measured detection delay from the last header, unchanged when no sample is queued: IMU maximum 0.14 s and pressure maximum 0.24 s over leads 0.00–0.10 s on a 0.10 s clock. A queued pressure sample at lead 0.05 s is still inside 0.15 s, so it is accepted and the next clock detects at 0.25 s, which is the timeout plus one clock step. A smooth 0.01 s clock still detects on the first sample past 0.05 s and 0.15 s. A continuing EKF pose does not clear a withhold. Real IMU-only, pressure-only, and simultaneous loss still withhold, and recovery is still 0.50 s, which remains long enough for the controller's latched 0.25 s fault.
- Deliberate IMU dropout in Gazebo, before this correction: health `ERROR` with imu age 0.095 s and pressure age 0.015 s, then `FAULT: state is 0.26 s old` and a zero wrench 0.2 s later.

## Seed-2 hold, left as recorded

The 10.2 mm peak is at simulation time 22.5 s, on 6 of 402 hold samples. The latched reference was 8.0068 m and did not move. The first hold sample was 6.8 mm from motionless truth.

A 400-trial stationary replay of `DepthRateFilter` with the simulated 200 Pa pressure noise (depth σ = 20.4 mm, `q = 0.01`) gives a 1-second mean offset whose median is 2.1 mm, 95th percentile 5.7 mm, 99th percentile 7.3 mm, and maximum 9.3 mm. None of the 400 means exceeded 10 mm. The reference offset alone fits the limit. The three closed-loop peaks were 8.3 mm, 9.4 mm, and 10.2 mm, so the loop adds a few millimetres on top of that offset and the runs already straddle the limit. Consistently staying under 10 mm is not supported by these results. The limit, the window, the gains, and `q` were not changed.

## Remaining concerns

- `q = 0.01` m²/s³ is still an unmeasured hypothesis.
- Horizontal position and velocity are not measured. Surge feedback and waypoint following on the estimate are not validated. The follower stays on ground truth.
- The same-clock reversal publishes one `ERROR` diagnostic before the queued sample is applied, then publishes `NOMINAL` and resumes state. A real dropout does not get that second sample, so the withhold stands.
- This health correction has not been run in Gazebo yet.

## Next validation step

Do not start the nine-run campaign. After an explicit decision to use Gazebo, rebuild is unnecessary for this edit because the install is the source tree, then run only:

```bash
python3 -u /home/ziad/rov-ros-workspace/log/localization_holdref_20261201/run_holdref.py
```

Write it to a new log directory first (the script currently writes into its own folder; copy it or change `ROOT` so `log/localization_holdref_20261201/` is not overwritten). Pass criteria stay the same. Confirm the arming health trace no longer withholds for 0.50 s when the same clock's IMU sample is fresh, and record whether a depth hold still crosses 10 mm. Stop processes afterward. Do not commit.

## Milestone checkpoint — 2026-12-07

Decision: Accept the sensor-based depth and heading localization milestone
for the graduation-project simulation baseline. Further accuracy optimization
is postponed in favor of pipeline inspection integration.

### Gazebo functional checks

1. Estimated-feedback depth control — PASS
   - Log: log/localization_quickcheck_20261207_171655/
   - Seed: 1
   - Depth hold error: 8.3 mm
   - Overshoot: 6.33%
   - Settling time: 2.60 s
   - Steady-state error: -0.73 cm
   - The controller used /rov/localization/state, not ground truth.

2. IMU-dropout safety — PASS
   - Log: log/localization_final_safety_20261207_173609/
   - Seed: 1
   - Dropout commanded: simulation time 18.10 s
   - Health ERROR: 19.00 s
   - Controller FAULT and zero wrench: 19.20 s
   - Command-to-zero interval: 1.10 s in simulation time.
   - This does not establish a physical hardware safety guarantee.

### Known limitations

- Horizontal position estimation and estimated-feedback waypoint following
  remain unvalidated.
- The depth-rate filter parameter q=0.01 remains provisional.
- Historical depth repeatability included a 10.2 mm hold error against
  the original 10 mm threshold.
- Gazebo factory service availability has been intermittent.
- Physical hardware validation remains outstanding.

### Next milestone

Implement practical pipeline navigation using the existing waypoint follower,
known pipeline geometry, and an explicitly documented position source.
Do not claim autonomous horizontal localization from IMU and pressure alone.

Development policy: use small, meaningful functional checks instead of
large repeatability campaigns unless a material failure justifies them.

### Pipeline navigation demo — 2026-12-07

One Gazebo Classic run of `ros2 launch rov_control pipeline_mission.launch.py`
on `config/routes/pipeline_demo.yaml` reached `DONE`. The route is a straight
subset of the existing pipe. The ROV descended at the spawn, followed the
inspection path east, and stopped near x = 12 m. Measured at `DONE`: horizontal
error 0.139 m, depth error about 0, speed 0.017 m/s. The controller stayed
`ACTIVE`. Log: `log/pipeline_demo_20261207/result.txt`.

This mission used simulation ground truth for position, depth, heading, and
surge. `/rov/state` was published by `ground_truth_state`, not by
`/rov/localization/state`. It does not validate estimated horizontal position,
estimated surge, or a camera.
