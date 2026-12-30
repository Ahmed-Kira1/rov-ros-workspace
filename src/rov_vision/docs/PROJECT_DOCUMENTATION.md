# Pipeline Leak & Crack Detection on Raspberry Pi 4 + Intel RealSense D435
### Technical Documentation: Model Optimization, Embedded Deployment and ROV Integration

| | |
|---|---|
| **Project** | Graduation project: AI-based pipeline defect detection for an ROV |
| **Classes** | `Leak` (kebocoran), `Crack` (keretakan), and since v1.3 **`Normal`** (healthy pipe; trained 3-class model pending field photos) |
| **Document version** | v2.0 (2026-12-30). See the change log at the end. |
| **Hardware** | Raspberry Pi 4 Model B (4 GB), Intel RealSense D435 depth camera |
| **Software** | Debian 13 "Trixie" (64-bit), Python 3.13, NCNN, librealsense 2.59.1, OpenCV 4.10 |

---

## 1. Summary

The original detector (YOLOv8**m**, 640 px, 52 MB) was accurate (test mAP50 = 0.988) but **too heavy for a Raspberry Pi 4**: it was estimated at under 1 FPS on the Pi CPU and needs PyTorch, which does not fit well in the Pi's memory.

We therefore:
1. **Retrained a lightweight YOLOv8n** (nano) at 320 px on the same dataset. Accuracy stayed close (test mAP50 = **0.971**, a drop of 1.7 points), with an **8x smaller** compute cost.
2. **Converted it to NCNN**, an inference engine optimized for ARM CPUs, so **no PyTorch runs on the Pi**.
3. **Built an inference program** that fuses the RGB detections with the **depth stream** of the RealSense to report the **distance (m) to each defect**.
4. **Deployed it on the Pi** as an auto-starting service with the **PipeSonar web dashboard** (live sonar view, alerts, mission gallery), automatic result logging and **network-independent operation** (plug-and-play Ethernet tether, own hotspot, any Wi-Fi).

**Measured on the Pi 4:** 9.6 FPS on stored images and **about 6 FPS live** (RGB + depth + detection + web stream).

---

## 2. System Architecture

```mermaid
flowchart LR
    CAM["RealSense D435<br/>RGB 640x480 + Depth 640x480 @15fps"] -->|USB| PI
    subgraph PI["Raspberry Pi 4 (inside ROV)"]
        ALIGN["Align depth to RGB"] --> PRE["Letterbox 320x320"]
        PRE --> NCNN["YOLOv8n (NCNN)"]
        NCNN --> NMS["Decode + NMS<br/>conf ≥ 0.5"]
        NMS --> DIST["Distance per box<br/>(median valid depth)"]
        DIST --> OUT["Results:<br/>CSV + hit images<br/>+ PipeSonar dashboard :80"]
    end
    OUT -->|"Ethernet tether<br/>10.10.10.1"| OP["Operator laptop<br/>browser"]
    OUT -.->|"PipeROV hotspot / any Wi-Fi<br/>(surface only)"| OP
```

---

## 3. Dataset

| Item | Value |
|---|---|
| Source | Pipeline Crack and Leakage Detection Dataset (`pipeline-defect-main`) |
| Images | 2,069 JPG, 480x320 px |
| Annotations | Pascal VOC (.xml) and YOLO (.txt), made with labelImg |
| Boxes | Leak 1,406, Crack 1,192 (2,598 total) |
| Split (new, fixed seed 42) | **Train 1,655 / Val 206 / Test 208** (80/10/10) |

The split is reproducible (`deploy/prepare_dataset.py`), so both models are compared on **the same unseen test images**.

> **Note:** the original YOLOv8m was trained on a different, unknown split, so some of our test images may have been in its training set. Its test score may therefore be slightly optimistic, and the real gap to YOLOv8n is probably smaller than measured.

---

## 4. Original Model Assessment

| Property | Value |
|---|---|
| Architecture | YOLOv8m (~25 M parameters) |
| Input | 640x640 |
| File size | 52 MB (`best.pt`) |
| Training | 100 epochs, best at epoch 87 |
| Validation | P 0.977, R 0.955, mAP50 0.972, mAP50-95 0.735 |

**Why it is not suitable for the Pi 4:**
- **Compute:** YOLOv8m at 640 px is about 79 GFLOPs per frame, which is estimated at 0.3–0.7 FPS on a Cortex-A72 CPU.
- **Memory:** PyTorch + Ultralytics + the RealSense driver on a Pi is tight and slow to load.
- **Format:** `.pt` needs PyTorch. ARM-optimized engines (NCNN, ONNX Runtime, TFLite) are much faster on the Pi.

---

## 5. Model Optimization

### 5.1 Retraining YOLOv8n
| Setting | Value | Reason |
|---|---|---|
| Model | YOLOv8n (3.0 M params, about 8.7 GFLOPs @640) | Smallest YOLOv8, built for edge devices |
| Image size | **320** | 4x fewer pixels than 640, and the dataset images are only 480x320 |
| Epochs | 150 (patience 30); stopped at epoch 133, best checkpoint used | |
| Batch | 16 | Fits the training GPU's 4 GB of memory |
| AMP | Off | Mixed precision is unreliable on the Maxwell training GPU |
| Cache | RAM | Faster data loading |
| Optimizer | AdamW (auto), lr 0.001667 | Ultralytics default |

**Training environment:** Windows laptop, NVIDIA Quadro M1200 (4 GB, Maxwell). We had to use **Python 3.11 + PyTorch 2.4.1 + CUDA 11.8**, because newer PyTorch builds dropped Maxwell GPU support. About 45–170 s per epoch.

### 5.2 Results on the test set (208 images)
| Model | Size | Precision | Recall | **mAP50** | mAP50-95 |
|---|---|---|---|---|---|
| YOLOv8m @640 (original) | 52 MB | 0.993 | 0.972 | **0.988** | 0.760 |
| **YOLOv8n @320 (deployed)** | 12.5 MB* | 0.958 | 0.940 | **0.971** | 0.706 |

\*NCNN file size (fp32). The nano model needs about **9x fewer FLOPs** per frame.

**Conclusion:** a 1.7-point mAP50 drop, within our 3-point acceptance limit, for roughly a 10x speed-up.

### 5.3 Export
- **NCNN** (`model.ncnn.param` + `.bin`): main runtime on the Pi.
- **ONNX** (`pipe.onnx`, opset 12): fallback, runs with OpenCV DNN.

**Export check (60 test images, on the PC):** NCNN and ONNX gave the same classes and count as the PyTorch model on **59/60 images**, with box coordinates within about 1 px.

---

## 6. Inference Program (`detect_realsense.py`)

### 6.1 Processing per frame
1. **Capture** RGB + depth at 640x480, 15 fps (USB 2.1-compatible mode).
2. **Align** depth to the RGB camera (`rs.align`), so each RGB pixel has a depth value.
3. **Spatial filter** on depth to reduce noise. Hole-filling is deliberately **off** because it invents depth values.
4. **Letterbox** to 320x320, normalize, then run **NCNN inference**.
5. **Decode** the YOLOv8 output (6 x 2100: cx, cy, w, h, score_leak, score_crack), apply the confidence threshold (**0.5**), then **class-wise NMS** (IoU 0.5).
6. **Distance:** median of the depth values inside the **central 50% of the box**, keeping only valid values (**0.1–10 m**). If fewer than 10% of pixels are valid, it reports "(no depth)".
7. **Output:** annotated frame (RGB with boxes | colorized depth map), CSV log, hit images and web stream.

### 6.2 Why the median over the central region?
Box edges often include background, and depth sensors have holes and noise. The median of the centre is robust to both.

### 6.3 Outputs
| Output | Location |
|---|---|
| **PipeSonar dashboard** (browser) | `http://<pi-ip>` (port 80; port 8000 also works). See §6.5 |
| Detection log | `~/pipe/results/<date_time>/detections.csv` (time, class, conf, distance_m, box, image) |
| Evidence images | `~/pipe/results/<date_time>/hits/*.jpg`, at most 1 per second while a defect is in view |
| Video (optional) | `--save-video` writes `video.mp4` |

### 6.5 PipeSonar web dashboard (`web_dashboard.py` + `dashboard.html`)
A website served **by the Pi itself**, with **no internet or external libraries** (pure HTML/JS/Canvas), so it works over the ROV tether. It has an underwater "sonar" theme and three tabs:

| Tab | Content |
|---|---|
| **LIVE** | Live video (RGB + boxes and depth map) with a scan-line effect and a flashing **"LEAK / CRACK DETECTED"** alert banner; counters (leaks, cracks, nearest defect in m, defects in view); a **sonar radar** that plots each defect by horizontal position (87° camera FOV) and distance (rings every 0.5 m), fading over 6 s; a **detection timeline** (10-s bins, last 30 min); a live **event log** |
| **MISSIONS** | One card per recording session (date, leak/crack counts and ratio bar, number of images). Clicking it opens an **evidence gallery** (zoomable images with class, confidence, distance and time) and a **CSV download** |
| **SYSTEM** | How to connect, the Pi's current IP addresses, model and camera info, uptime |

**API (JSON):** `/api/status`, `/api/sessions`, `/api/session/<run>`, `/files/<run>/<file>`, `/stream` (MJPEG), `/snapshot.jpg`. File access is restricted to the results folder (path traversal is blocked; tested).

### 6.4 Command-line options
`--conf` (default 0.5), `--iou`, `--imgsz` (320), `--skip N` (detect every N+1 frames), `--port` (8000, 0 = off), `--save-video`, `--show` (local monitor), `--source <folder>` (test without camera), `--model <ncnn dir | .onnx>`.

---

## 7. Raspberry Pi Deployment

### 7.1 Software stack
| Component | How it was installed |
|---|---|
| OS | Raspberry Pi OS 64-bit, based on Debian 13 Trixie (Raspberry Pi Imager) |
| librealsense 2.59.1 + pyrealsense2 | **Built from source** with the RSUSB backend (no kernel patch needed), about 50 min on the Pi |
| numpy, OpenCV 4.10 | Debian packages (`python3-numpy`, `python3-opencv`) |
| NCNN | `pip` inside the venv `~/pipe-env` (with access to system packages) |

### 7.2 Auto-start service
`/etc/systemd/system/pipe-detector.service`:
- Starts at boot **with no network dependency**.
- Restarts automatically if it stops (`Restart=always`).
- Allowed to use port 80 without root (`CAP_NET_BIND_SERVICE`).
- Runs as user `pi` from `/home/pi/pipe`.

### 7.3 Files on the Pi (`/home/pi/pipe`)
`detect_realsense.py`, `web_dashboard.py`, `dashboard.html`, `models/`, `pipe-detector.service`, `setup_pi.sh`, `setup_offline_network.sh`, `add_wifi.sh`, `snapshot.py`, `snapshot_loop.py`, `check_cam.sh`, `FIELD_TEST_GUIDE.md`, `results/`.

---

## 8. Offline Operation in the ROV

**The detector does not need any network.** Detection, distance measurement and saving all run on the Pi. A network is only needed to **watch live** or **download results**.

Underwater, **Wi-Fi does not work**: 2.4 GHz radio is absorbed within a few centimetres of water. The Pi is therefore **not tied to any one Wi-Fi network** and can be reached in every situation:

| Mode | When | How to connect | Open |
|---|---|---|---|
| **Ethernet tether** | ROV underwater | Plug the laptop's Ethernet into the tether. **No settings needed**: the Pi runs a DHCP server on eth0 and gives the laptop an address automatically | **http://10.10.10.1** |
| **PipeROV hotspot** | Surface/bench, no known Wi-Fi | The Pi creates its own Wi-Fi **`PipeROV`** (password `pipe2026rov`) automatically if no saved Wi-Fi is found within 60 s of boot | **http://10.42.0.1** |
| **Any saved Wi-Fi** | Lab, university, phone hotspot | Add networks with `sudo bash ~/pipe/add_wifi.sh "SSID" "password"`. The Pi joins whichever is in range | The Pi's IP (shown on the SYSTEM tab / router), or `http://pi.local` on phones |
| **No connection** | Autonomous dive | None. Everything is saved and viewed after recovery (MISSIONS tab) | n/a |

**How it is implemented (NetworkManager):**
- `rov-tether` profile on eth0: `ipv4.method shared`, addresses `10.10.10.1/24` and `192.168.50.2/24`, which makes the Pi a DHCP server and gateway for the cable.
- `pipe-hotspot` profile: Wi-Fi access point, lowest priority, so it only activates when no saved network is available. A boot watchdog (`pipesonar-hotspot.service`) forces it on after 60 s without Wi-Fi.
- Saved Wi-Fi profiles: priority 50, with only 2 autoconnect retries so the fallback happens quickly.
- `avahi-daemon` advertises **pi.local** (mDNS). Windows often does not resolve `.local` names, so the fixed IPs are the primary links.

> **Caution:** because eth0 acts as a DHCP server, do not plug the Pi into a building/university network switch. Connect it directly to a laptop or to the tether.

> For long tethers (more than 100 m), standard Ethernet is not enough. Use a **powerline / HomePlug or VDSL tether adapter pair** (common in ROVs, e.g. Blue Robotics Fathom-X), which carries Ethernet over 2 twisted wires. The Pi configuration stays the same.

**Clock:** the Pi 4 has no real-time clock. Offline, timestamps continue from the last saved time (`fake-hwclock`). For accurate times, add an RTC module (e.g. DS3231) or let the Pi sync once on Wi-Fi before the dive.

---

## 9. Testing & Validation

| Test | Result |
|---|---|
| Test-set accuracy (208 images) | mAP50 0.971, mAP50-95 0.706 |
| NCNN vs PyTorch agreement | 59/60 images identical, boxes within about 1 px |
| Inference speed on the PC CPU | NCNN 27 ms/img, ONNX 92 ms/img |
| **Speed on the Pi 4, stored images** | **9.6 FPS** |
| **Speed on the Pi 4, live camera** | **about 6 FPS** (RGB + depth + detection + web) |
| Single-frame inference on the Pi | 176 ms (includes camera and depth processing) |
| Depth validity | 100% valid pixels on normal surfaces; distances 0.35–3 m consistent with the scene |
| Live trial (laptop screen, room) | False positives on non-pipe objects (clothing, emoji, icons) at confidence 0.55–0.78. This led to raising the threshold to 0.5 and the depth-validity filter |

### Known limitations
1. **Domain gap:** the model was trained only on pipe images. Unfamiliar scenes (screens, clothes) can trigger false "Leak" detections, so field data from the real pipes should be collected and added to training.
2. **Underwater appearance** (turbidity, blue/green colour shift, artificial lighting) differs from the training images. Fine-tuning on underwater footage is recommended.
3. **Depth sensing underwater:** the D435 uses infrared stereo. **Infrared is absorbed strongly by water, so depth works only up to roughly 0.3–1 m underwater,** and needs a flat port housing. Calibration in water is required.
4. **USB 2.1:** the current cable runs at USB 2.1, which limits resolution and frame rate. A USB 3 cable is recommended.
5. Small or faint defects may score below 0.5. The threshold can be tuned (`--conf`).

---

## 10. Problems Encountered and Solutions

| Problem | Cause | Solution |
|---|---|---|
| PyTorch would not use the training GPU | Quadro M1200 (Maxwell) dropped from new CUDA builds; Python 3.14 | Separate Python 3.11 env with PyTorch 2.4.1 + CUDA 11.8 |
| Evaluation hung on Windows | Windows multiprocessing needs a `__main__` guard | Added the guard; `workers=0` for evaluation |
| NCNN crashed (silent native crash) | `ncnn.Mat` referenced a temporary numpy buffer that was freed | Keep the buffer alive and `clone()` the Mat |
| `numpy<2` compiled from source on the Pi | No wheel for Python 3.13 | Use Debian's `python3-numpy` / `python3-opencv` |
| Pi not visible over USB | A Pi 4 does not network over a plain USB cable | Configured Wi-Fi via Raspberry Pi Imager, found the IP by subnet scan |
| Camera not detected (`error -71`) | Faulty / charge-only USB cable | Replaced the cable |
| Distances of 65.54 m | Sensor "no data" value (65535 x 0.001) treated as real | Valid range 0.1–10 m, minimum valid-pixel ratio, hole-filling off |
| False alarms on screens/clothes | Domain gap and low threshold | Threshold 0.35 → 0.5; test on real pipes |
| Wi-Fi unavailable in the ROV | Radio does not travel through water | Ethernet tether (static IP), fallback hotspot, offline logging |
| Live links did not open off the lab Wi-Fi | Pi tied to `DLink`; tether needed manual laptop IP; `:8000` port hard to remember | Pi is DHCP server on the tether (`10.10.10.1`), 60-s hotspot watchdog, `add_wifi.sh` for any network, dashboard on port 80 (+8000) |
| `pi.local` not resolving on Windows | Windows mDNS support is limited | Fixed IPs used as primary links; `pi.local` kept for phones |

---

## 11. Recommendations / Future Work
0. **Fine-tune on the real pipe (in progress, v1.2):** the first field test showed weak crack detection on the team's own pipe. Plan: capture 150–300 frames with the dashboard's 📸 button (different angles, distances, lighting, plus frames *without* defects), label them in Roboflow/labelImg (Leak/Crack), merge with the original dataset and fine-tune YOLOv8n for about 50 epochs, then re-export to NCNN.
1. **Collect real field data** from the ROV (pipes, underwater lighting) and fine-tune YOLOv8n.
2. **Underwater depth:** test the D435 in a tank, or consider sonar / laser-line depth for longer ranges.
3. **Speed:** INT8 quantization in NCNN (about 1.5–2x), or a Raspberry Pi 5 / Hailo-8L accelerator (more than 30 FPS).
4. **USB 3 cable** for higher resolution and stable depth.
5. **Add an RTC** for reliable timestamps offline.
6. **Tracking** (e.g. ByteTrack) to count each defect once instead of per frame.
7. **Report generator:** merge CSV + images into a PDF inspection report after each dive.

---

## Appendix A: Repository Layout (laptop, `d:\GRAD\Result_AI\`)
| Path | Description |
|---|---|
| `best.pt` | Original YOLOv8m model |
| `YOLO_Training_Results.xlsx` | Original training log |
| `pipeline-defect-main/` | Dataset |
| `deploy/prepare_dataset.py` | Builds the 80/10/10 split and `pipe.yaml` |
| `deploy/train_nano.py` | Trains YOLOv8n and compares against the original |
| `deploy/finish.py` | Test-set comparison |
| `deploy/export_pi.py` | Export to NCNN + ONNX |
| `deploy/verify_pi.py` | Checks that exported models match PyTorch |
| `deploy/runs/yolov8n_320/` | Training run: weights, curves, `results.csv` |
| `deploy/pi/` | **Everything that runs on the Pi** |
| `deploy/get_results.py` | Downloads results from the Pi |
| `deploy/test_dashboard.py` | Local test of the dashboard and API |
| `deploy/FIELD_TEST_GUIDE.md` | Short operator guide |
| `deploy/PROJECT_DOCUMENTATION.md` | This document |

## Appendix B: Quick Operation
1. Power on the ROV/Pi. The detector starts automatically (about 30 s).
2. Plug the laptop into the tether and open **`http://10.10.10.1`** (no laptop settings needed).
3. Watch the **LIVE** tab. After the dive, open **MISSIONS** to review images and download the CSV (or run `python get_results.py`).

---

## Change Log
| Version | Date | Changes |
|---|---|---|
| v1.0 | 2026-10-31 | Initial document: model optimization, Pi deployment, live view, offline/ROV networking |
| v1.1 | 2026-10-31 | **PipeSonar web dashboard** (live sonar radar, alerts, timeline, mission gallery, CSV download; fully offline). **Network-independent operation**: plug-and-play Ethernet tether (Pi DHCP server, `10.10.10.1`), PipeROV hotspot watchdog, `add_wifi.sh` for any network, port 80 + 8000, mDNS `pi.local`. Service now restarts always |
| v1.2 | 2026-11-19 | First real-pipe field test findings: (1) live video black and (2) growing delay over the hotspot (MJPEG stream buffers on slow links), and (3) weak crack detection (domain gap). Fixes: video replaced by **latest-frame pull** (`/frame.jpg`, so the delay can't grow), preview downscaled to 800 px; **separate crack threshold** `--conf-crack 0.30` (Leak stays 0.5); **📸 Capture button** (or SPACE) saves clean frames to `~/pipe/captures/` to build a dataset of the real pipe for fine-tuning; `UPDATE_PI.bat` one-click updater that finds the Pi on any network |
| v1.3 | 2026-11-19 | **Third class "Normal" (healthy pipe).** (a) Immediate: a **pipe status** shown on the video and dashboard (🟢 PIPE NORMAL / 🔴 DEFECT DETECTED / ⚪ NO PIPE IN VIEW), smoothed over 5 frames; class names now read from the model's `metadata.yaml`, so any number of classes works; Normal is not logged to the CSV. (b) Trained 3-class model pipeline: `get_captures.py` (copy photos from the Pi), `LABELING_GUIDE_3CLASS.md` (ids 0 Leak, 1 Crack, 2 Normal), `train_3class.py` (merge original + own photos 3x oversampled, fine-tune from the 2-class model, stronger colour/light augmentation, per-class test AP, NCNN export), `UPDATE_PI.bat` installs it and keeps the old model as a backup |
| v1.4 | 2026-11-19 | **Ignore non-pipe objects (false alarms).** (a) Runtime filters in `filter_false_alarms()`: **persistence** (defect must appear in 2 consecutive frames, IoU > 0.3, `--persist`), **distance gate** 0.1–2.0 m (`--min-dist/--max-dist`, optional `--require-depth`), **size gate** 0.2–60% of the image (`--min-area/--max-area`); the Normal class is never filtered; the count of rejected boxes is shown on the dashboard. Unit-tested (`test_filters.py`). (b) **Hard-negative mining:** dashboard button **🚫 Not a defect** (key N) saves the frame to `captures/negatives/`; `train_3class.py` adds these (plus `negatives_extra/`) as empty-label images so the model learns to ignore those objects |
| v1.5 | 2026-11-19 | **Speed / latency.** Field report: still too slow. The old loop ran everything serially every frame (wait for camera → depth **align** → spatial filter → detect → colourise depth → resize/encode). Changes: (1) **camera thread** always keeps only the newest frame (no stale-frame backlog); (2) **depth aligned on demand**: only when a defect needs a distance, plus once per second for the depth panel (alignment was the most expensive step); (3) spatial filter off by default (`--spatial` to enable); (4) depth map shown as a small **picture-in-picture** refreshed every 1 s (`--depth-every`); (5) **JPEG encoding moved to its own thread**, capped at 10 fps (`--view-fps`), 640 px wide; browser frame about 45% smaller |
| v1.6 | 2026-11-20 | **Second field test (teal tube with a black-marker "crack", held in a hand).** Findings: (a) the Pi was still running the old version (update not yet installed); (b) the model boxed hands, the keyboard and the Pi board as Crack/Leak, and was inconsistent on the marker line, a **domain gap** (trained only on large water-pipe photos); (c) "no depth" because the tube was held closer than about 0.2 m. **Design change:** the 3rd class becomes **`Pipe`** (box around the whole visible pipe) instead of `Normal`. On the Pi a **pipe gate** (`on_pipe()`) accepts a Crack/Leak only if its centre lies on a pipe box detected in the last 5 frames (15% margin), so hands and other objects are ignored by design; status DEFECT / PIPE NORMAL / NO PIPE (`--no-pipe-gate` to disable). This avoids the label conflict of a "Normal" class (healthy parts of defect photos). New **`autolabel_pipe.py`**: pre-labels photos automatically (Pipe = largest region of the pipe colour, HSV; Crack = dark line-like marks on the pipe), so the user only checks and fixes them in labelImg. Labeling guide and `train_3class.py` updated (classes Leak, Crack, Pipe) |
| v1.7 | 2026-11-20 | **Two-stage detection: find the pipe first, then inspect only the pipe.** Field screenshot: the laptop screen was still boxed as Crack (the 3-class model is not trained yet). New `pipe_finder.py`: **Stage 1** finds the pipe by its **calibrated colour** (HSV) plus a **shape test** (long solid bar: rotated-rect aspect ≥ 2, solidity ≥ 0.6); no pipe means status NO PIPE and **the defect model is not run at all**. **Stage 2** runs YOLOv8n **only on the enlarged pipe crop** (better resolution for thin cracks), and keeps a defect only if its centre lies **on the pipe surface mask** (background inside the crop is ignored). An extra classical **dark-line crack detector** (`find_marks`: pixels darker than 0.5 x the pipe brightness, elongation ≥ 2.5) finds crack lines / marker cracks on the pipe. Dashboard: **🎯 Set pipe colour** (put the pipe in the centre square, press, and the colour is saved to `pipe_color.json`; grey/white pipes handled by brightness). Default colour measured from the field (teal tube H≈90, S≈200, V≈170 → H 84–97, S≥140, V≥105). **Verified on real field images:** tube found and the marker crack detected (0.95); hand, green Pi board, laptop screen and depth panel rejected (`test_pipe_finder.py`). Options: `--pipe-detect auto|color|model|off`, `--no-marks`. Once the 3-class model is trained, `auto` switches to the model's Pipe class |
| v1.8 | 2026-11-27 | **3-class model trained (Leak, Crack, Pipe) + pipe-first pipeline + speed.** (1) **Colour-independent Pipe labels** for the original dataset made automatically (`build_dataset3.py`): the pipe is the darker long band against the light pool tiles (Otsu brightness threshold + shape test aspect ≥ 1.4, solidity ≥ 0.55), kept only if it contains the labeled defects; **1,734/2,069 images (84%)** got a Pipe box (visually checked). (2) **Training** YOLOv8n @320 fine-tuned from the 2-class model, 80 epochs (about 1h40 on the Quadro M1200), **colour-blind augmentation** (hue rotated over the whole colour wheel `hsv_h=0.5`, strong saturation/brightness, rotation ±15°, scale, flips) so the pipe is learned by **shape**. **Test set (208 unseen):** Leak AP50 **0.989**, Crack **0.950**, Pipe **0.978**, all mAP50 **0.972**, mAP50-95 0.750. (3) **Pipeline on the Pi (mode `hybrid`, automatic with this model):** Stage 1, ONE fast pass over the whole frame finds the pipe(s) with the Pipe class, plus the calibrated pipe finder (🎯) for pipes the model has never seen (e.g. the team's teal tube); Stage 2, zoom: a small/far pipe (< 30% of the frame) is cropped and checked again at full model resolution (every 2nd frame) so thin cracks become visible, and dark line marks on calibrated pipes count as Crack; Stage 3, gate: a Crack/Leak counts only if it lies on a pipe (seen in the last 5 frames) and passes the persistence/distance/size filters. Status: DEFECT / PIPE NORMAL / NO PIPE. (4) **Results:** on 208 unseen test images the pipe was found in 88% and a defect flagged in 85%; laptop-screen scene → NO PIPE (false alarm removed); teal tube: not recognised by the model alone (domain gap), but recognised in hybrid mode and the marker crack detected (0.95). Laptop-CPU inference 56 ms/frame. **Limitation:** the Pipe class has only seen grey underwater pipes; capture 📸 photos of the team's pipes and retrain (`train_3class.py`) for full colour independence |
| v1.9 | 2026-12-04 | **Experiment: retraining with a larger synthetic dataset (v4).** Downloaded 5,640 texture photos (DTD) + 128 everyday scenes (COCO128) as backgrounds; `make_synthetic.py` generated **7,000 images**: 3,000 real pipes (with their defects) recoloured, rotated and pasted on new backgrounds, 2,500 drawn cylinders with realistic shading plus drawn cracks/leaks, and 1,500 no-pipe negatives (scenes, textures, pipe-like distractors). Dataset4 = 9,069 images (8,071 train / 790 val / 208 real test). Training: 40 epochs from v3 (memory-limited laptop, 8 GB RAM: 2 workers, disk cache; interrupted at epoch 33 and resumed). **Result on the 208 REAL test images:** v4 Leak 0.961 / Crack 0.938 / Pipe 0.979 / mAP50 0.959 vs v3 0.989 / 0.950 / 0.978 / 0.972; status test v4 172/208 DEFECT vs v3 176/208; everyday scenes: v3 2/32 and v4 3/32 pipe false alarms, 0 defect false alarms for both; neither model recognises the teal tube alone. **Decision: v3 stays on the Pi** (v4 kept in `pi/models/pipe4_ncnn_model`). **Conclusion:** synthetic pipes do not replace real photos of the target pipe; the remaining gap (teal tube, real cracks) needs real 📸/🚫 photos from the team's own setup, which the pipeline (`get_captures.py` → `autolabel_pipe.py` → `train_3class.py`) is ready for |
| v2.0 | 2026-12-30 | **Dark-pipe support, camera-retry resilience, v5 model deployment, 15 FPS & crack-threshold tuning, and live ROS 2 Pi bridge.** (1) `pipe_finder.py`: added dark/black-pipe HSV mode, k-means centre-cluster calibration (handles thin pipes without sampling wall background), and brighter-line crack detection on dark pipes (`median < 110`). (2) `detect_realsense.py`: added non-crashing RealSense retry loop so the PipeSonar dashboard stays reachable on ports 80/8000 and reports `CAMERA NOT CONNECTED` whenever the camera is unplugged (root cause of earlier port-80 connection refused). (3) **Model v5** (`dataset5`, `train_v5b.py`, NCNN at `pi/models/pipe5_ncnn_model`): combined all real data + 17 auto-labelled photos of the team's black/dark-grey PVC pipe (15 train ×15, 3 held-out test) + 1,500 user-pipe defect cut-outs + 1,800 multi-material pipes + 1,200 recoloured transplants + 900 negatives. Test mAP50 = **0.947** (Leak 0.970, Crack 0.904, Pipe 0.968); on 208 real defect test images: 175/208 DEFECT (vs v3 176/208), 0/32 defect false alarms on COCO scenes; on 29 user-pipe photos: **29/29 pipe detected** (3/3 held-out) vs v3 13/29 (1/3 held-out). Deployed v5 to Pi with v3 preserved in `models/pipe3_backup`. (4) **Performance & sensitivity tuning** (`pipe-detector.service`): set `--fps 15 --view-fps 15 --skip 2 --no-refine --depth-every 3 --conf-crack 0.22`, raising live Pi FPS from 3.8 → **9.5–10.6 FPS** even while power-throttled at 600 MHz (full 15 FPS expected with an official 5.1V 3A supply), and catching thin diagonal saw-cut cracks (`conf=0.272`) with 0/32 false alarms on everyday scenes. (5) **ROS 2 live integration (`rov_vision`)**: added `pi_vision_bridge_node` + `pi_bridge.launch.py` + unit tests (`test_pi_bridge.py`, 12/12 passing) streaming live frames and detections from `10.10.10.1` / `10.42.0.1` onto `/rov/vision/{status,detections,pipe_offset,obstacles,annotated_image}` and `/rov/camera/image_raw`, plus standalone `view_live_camera.py` viewer |
