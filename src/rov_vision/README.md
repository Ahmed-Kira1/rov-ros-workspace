# `rov_vision` — Underwater Pipeline & Defect Detection

ROS 2 computer vision package for the ROV graduation project: real-time **pipeline localization** and **defect detection (`Leak`, `Crack`, `Pipe`)** using a lightweight **YOLOv8n @ 320 px** model (NCNN on ARM/Pi or ONNX via OpenCV DNN on Ubuntu/x86) fused with a classical hybrid pipe finder and optional depth distance estimation.

---

## Features

- **3-class YOLOv8n (`Leak`, `Crack`, `Pipe`)**: `mAP50 = 0.972` on 208 unseen test images (`Leak 0.989`, `Crack 0.950`, `Pipe 0.978`).
- **Automatic backend fallback**: uses **NCNN** (`models/pipe3_ncnn_model/`) when `ncnn` is installed (fast on Raspberry Pi 4), and automatically falls back to **ONNX via OpenCV DNN** (`models/pipe.onnx`) on standard ROS 2 Ubuntu machines with zero extra pip installs.
- **Hybrid two-stage pipeline**:
  1. Whole-frame YOLOv8n + calibrated colour/shape `PipeFinder`.
  2. Zoomed second pass on small/far pipes + dark-line crack detector (`find_marks`).
  3. False-alarm filtering: pipe gate (defects must lie on a pipe), size gate, optional depth range gate (`0.1–2.0 m`), and temporal persistence across frames.
- **Zero `cv_bridge` dependency**: pure-NumPy `sensor_msgs/Image` conversion avoids NumPy/OpenCV ABI mismatches across ROS 2 Humble/Jazzy.
- **Standalone Raspberry Pi 4 + RealSense D435 deployment** (`pi_deploy/`): includes the offline **PipeSonar** web dashboard, systemd service, and Ethernet tether / hotspot network scripts.

---

## ROS 2 Topics

### Subscribed Topics

| Topic | Type | Description |
|---|---|---|
| `/rov/camera/image_raw` | `sensor_msgs/Image` | Live RGB/BGR inspection camera stream (matches Gazebo Classic camera on `feat/pipeline-demo`). |
| `/rov/camera/depth/image_raw` | `sensor_msgs/Image` | Optional aligned depth stream (`16UC1` mm or `32FC1` m) for per-defect distance estimation. |
| `/rov/system/mode` | `std_msgs/String` | Optional system mode from `rov_comms_params`. |

### Published Topics

| Topic | Type | Description |
|---|---|---|
| `/rov/vision/status` | `std_msgs/String` | Smoothed pipe status: `DEFECT`, `NORMAL`, or `NO_PIPE`. |
| `/rov/vision/detections` | `std_msgs/String` | JSON payload with timestamp, status, FPS, rejected count, `pipes`, and `defects` (class, confidence, bbox, normalized `x_err`/`y_err`, `distance_m`). |
| `/rov/vision/pipe_offset` | `geometry_msgs/PointStamped` | Primary pipe centre offset (`x` in `[-1, 1]` +right, `y` in `[-1, 1]` +down, `z = 1.0` if pipe visible else `0.0`). |
| `/rov/vision/obstacles` | `geometry_msgs/PoseArray` | Projected 3D defect/obstacle poses in `camera_mount` frame (matches workspace Vision -> Planner contract). |
| `/rov/vision/annotated_image` | `sensor_msgs/Image` | Live `bgr8` annotated image with boxes, status banner, and FPS (viewable in RViz). |

---

## Build & Run (ROS 2)

```bash
# From the workspace root
colcon build --packages-select rov_vision
source install/setup.bash

# Launch with default config (subscribes to /rov/camera/image_raw)
ros2 launch rov_vision rov_vision.launch.py
```

### Running with the Gazebo Pipeline Inspection Demo

In terminal 1 (Gazebo simulation + ROV inspection camera):
```bash
ros2 launch rov_control pipeline_mission.launch.py gui:=true autostart:=true
```

In terminal 2 (ROV Vision node):
```bash
ros2 launch rov_vision rov_vision.launch.py
```

In terminal 3 (inspect live outputs or open RViz):
```bash
ros2 topic echo /rov/vision/status
ros2 topic echo /rov/vision/detections
# In RViz (src/rov_control/rviz/inspection_dashboard.rviz), add an Image display on /rov/vision/annotated_image
```

### Key Parameters (`config/rov_vision.yaml`)

- `image_topic` (default `/rov/camera/image_raw`)
- `depth_topic` (default `/rov/camera/depth/image_raw`)
- `pipe_detect_mode`: `auto` | `hybrid` | `color` | `model` | `off`
- `conf_leak` (`0.50`), `conf_crack` (`0.30`), `conf_pipe` (`0.40`), `iou` (`0.50`)
- `persist` (`2` frames), `use_pipe_gate` (`true`), `use_refine` (`true`), `use_marks` (`true`)
- `publish_annotated` (`true`)

---

## Running Unit Tests

```bash
pytest src/rov_vision/test
```

---

## Live Raspberry Pi Camera -> ROS 2 Bridge

When the real Raspberry Pi 4 + RealSense D435 is connected over Ethernet (`10.10.10.1`) or PipeROV Wi-Fi (`10.42.0.1`), you can stream its live frames and detections directly into the ROS 2 workspace (same topics as `rov_vision_node`):

```bash
# Build once
colcon build --packages-select rov_vision
source install/setup.bash

# Start the live Pi bridge (auto-discovers 10.10.10.1 or 10.42.0.1)
ros2 launch rov_vision pi_bridge.launch.py
```

Then inspect live ROS 2 topics or open RViz:
```bash
ros2 topic echo /rov/vision/status
ros2 topic echo /rov/vision/detections
```

---

## Raspberry Pi 4 + RealSense D435 Standalone Deployment

All scripts for running directly on the ROV's Raspberry Pi 4 with the Intel RealSense D435 and the offline **PipeSonar** web dashboard are in [`pi_deploy/`](pi_deploy/).

Full technical documentation, field testing guide, and 3-class labeling guide are in [`docs/`](docs/):
- [`docs/PROJECT_DOCUMENTATION.md`](docs/PROJECT_DOCUMENTATION.md)
- [`docs/FIELD_TEST_GUIDE.md`](docs/FIELD_TEST_GUIDE.md)
- [`docs/LABELING_GUIDE_3CLASS.md`](docs/LABELING_GUIDE_3CLASS.md)
