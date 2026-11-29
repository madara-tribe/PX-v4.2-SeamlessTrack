# PX v4.2 — SeamlessTrack

> **Archived.** This is an earlier version of the PX tracking system, kept as a development log.
> The current version is **[PX v4.4 — Jetson Tracker](https://github.com/madara-tribe/PX-v4.4-JetsonTracker)**.

PX v4.2 is a newer version of [v4.1 SmoothTrack](https://github.com/madara-tribe/PX-v4.1-SmoothTrack).
It turns the one-axis tracker into a **two-axis pan-tilt tracker** and restructures the system:
the servo node is rewritten in C++ and runs in the same process as the vision node, and a
WATCH ↔ DETECT_TRACK state machine keeps the system idle until something moves.

## What improved over v4.1

| | v4.1 SmoothTrack | v4.2 SeamlessTrack |
|---|---|---|
| Axes | Pan only (1 servo) | Pan and tilt (2 servos, X = D10, Y = D9) |
| Servo node (px3) | Python + Telemetrix library, separate process | C++ (`Px3ServoNode`). The Telemetrix serial protocol is implemented directly over POSIX serial |
| Process layout | px2 and px3 as two processes | px2 and px3 in **one process**, one `MultiThreadedExecutor` (4 threads) |
| Operating modes | Always detecting | **WATCH** (320×240, 2 fps, frame-difference motion check) ↔ **DETECT_TRACK** (1920×1080, 30 fps, YOLO) |
| Control | Pixel error → angle, absolute command | Per-axis **PD controller** on a cumulative angle, with a per-frame step limit and clamping |
| Pixel → angle | Small-angle `HFOV / width` | Camera intrinsics from a checkerboard calibration (`calib_result.yaml`), with a check of the calibrated resolution |
| Gain tuning | By hand | Offline grid search over Kp / Kd on a recorded trajectory (`tools/gain_simulation/`) |
| Wake-up sensor | — | First PIR watch node (`px_pir_cpp`, SB612B on D2). This became the PIR wake-up of v4.3 |

## What this version achieved

- **Two-axis tracking.** Yaw and pitch errors are computed with the same geometry and sent as one `AbsResult` (x_angle, y_angle). The physical inversion of the tilt axis is handled only in px3.
- **A cleaner node structure.** px2 (vision and control) and px3 (servo driver) are separate ROS 2 nodes with clear topics, but they share one process, so there is no extra process hop for each command.
- **A C++ servo driver.** There is no C++ Telemetrix library, so the needed subset of the protocol was implemented in C++ (servo attach / write / detach in px3; pin mode and digital reports in `px_pir_cpp`). The firmware on the Arduino is unchanged.
- **A state machine.** The system watches at low resolution and low frame rate, wakes up on motion (or on `/px_wakeup`), tracks, and returns to WATCH after `lost_max_frames` frames without a detection.
- **Calibrated geometry and simulated gains.** The camera intrinsics and the PD gains were chosen from measurements and simulation, not by eye. See [docs/control_design.md](docs/control_design.md).

## System

```
            ┌──────────────────────── one process (MultiThreadedExecutor) ────────────────────────┐
USB camera ─▶ px2: WATCH (motion) ↔ DETECT_TRACK (YOLOv7-tiny → PD) ──inference──▶ px3: Telemetrix ─┼─USB serial─▶ Arduino ─▶ pan / tilt servos
            │                     ◀── px3_ack / px3_ready ────────────────────────────            │
            └──────────────────────────────────────────────────────────────────────────────────────┘
```

### State machine

```
WATCH  (320×240 @ 2 fps, frame differencing)
   │  motion detected  OR  /px_wakeup = true
   ▼
DETECT_TRACK  (1920×1080 @ 30 fps, YOLOv7-tiny → PD control → servo command)
   │  no detection for lost_max_frames frames
   └──────────────────────────────▶ WATCH
```

### ROS 2 topics

| Topic | Type | Direction | Description |
|---|---|---|---|
| `inference` | `custom_msgs/AbsResult` | px2 → px3 | Absolute servo angles (x_angle, y_angle, degrees) |
| `px3_ack` | `std_msgs/Bool` | px3 → px2 | ACK after a servo command |
| `px3_ready` | `std_msgs/Bool` | px3 → px2 | Latched: servo hardware is ready |
| `px_wakeup` | `std_msgs/Bool` | external → px2 | Force DETECT_TRACK mode |

## Hardware

- Ubuntu PC (inference on CPU, ONNX Runtime), ROS 2 Foxy in Docker (Ubuntu 20.04)
- USB camera: Logitech Brio 100 (udev rule in `Docker/setup_udev/`)
- Arduino UNO running Telemetrix4Arduino, USB serial `/dev/ttyACM0`
- Two hobby servos on a pan-tilt mount: X (pan) = D10, Y (tilt) = D9
- Optional: PIR sensor SB612B on D2 (for `px_pir_cpp`)

## Repository layout

| Path | Content |
|---|---|
| `SeamlessTrack/px2` | `OnnxInferenceNode`: camera, motion check, YOLO, PD control (`include/control/axis_pd_controller.hpp`), calibration loader (`include/vision/`) |
| `SeamlessTrack/px3` | `Px3ServoNode` and `TelemetrixSerial` (C++) |
| `SeamlessTrack/px3_launch` | `px3_system_launch.py` |
| `SeamlessTrack/custom_msgs` | `AbsResult.msg` |
| `SeamlessTrack/px_pir_cpp` | PIR watch node (prototype) |
| `legacy/` | Intermediate C++ servo nodes from the Python → C++ move ([legacy/README.md](legacy/README.md)) |
| `tools/camera_calibration` | Checkerboard capture, intrinsic calibration and validation scripts |
| `tools/servo_calibration` | Servo range / backlash test tools |
| `tools/gain_simulation` | Offline PD gain search |
| `docs/` | [Control design notes](docs/control_design.md), [development log](docs/dev-log/README.md) |
| `Docker/`, `bash/` | Build and run scripts |

## Build and run (for reference)

Model files are not included. Put `yolov7Tiny_640_640.onnx` (640×640, COCO) in `SeamlessTrack/px2/weights/`.
The camera calibration `calib_result.yaml` is in the same folder; recalibrate if you change `active_width` / `active_height`.

```bash
cd Docker && make run                     # builds the image "test"
PX_WORKSPACE=/path/to/ros2_ws ./run.sh    # starts the container
# inside the container
colcon build --packages-select custom_msgs px3 px2 px3_launch && source install/setup.bash
./bash/run.sh                             # ros2 launch px3_launch px3_system_launch.py ...
```

Force a wake-up from another terminal:

```bash
ros2 topic pub --once /px_wakeup std_msgs/msg/Bool '{data: true}'
```

### Main launch parameters

| Parameter | Default | Description |
|---|---|---|
| `camera_path` | `/dev/video2` | V4L2 device |
| `watch_width` / `watch_height` / `watch_fps` | 320 / 240 / 2.0 | Camera setting in WATCH |
| `motion_diff_thresh` | 25 | Pixel threshold for frame differencing (0–255) |
| `motion_ratio_thresh` | 0.01 | Ratio of changed pixels that counts as motion |
| `motion_min_frames` | 2 | Frames with motion needed to wake up |
| `lost_max_frames` | 15 | Frames without detection before returning to WATCH |
| `thirds_target` | `center` | Horizontal setpoint: `center`, `left` or `right` |
| `xmin` / `xmax`, `ymin` / `ymax` | 0 / 350, 20 / 90 | Servo limits (degrees) |
| `x_center_deg` / `y_center_deg` | 30 / 20 | Home position (degrees) |
| `serial_port` / `baudrate` | `/dev/ttyACM0` / 115200 | Arduino serial |

PD gains are constants in `px2/include/inference.h`: Kp = 0.6, Kd = 0.6 for both axes, `MAX_STEP` = 5° per frame.
(In v4.3 these settings caused a pendulum-like oscillation, which was fixed there.)

## PX evolution

| Version | What changed | Hardware |
|---|---|---|
| v4.0 DeepTrack | First end-to-end pipeline: YOLOv7-tiny + MiDaS depth → 1-axis servo | PC, USB camera, Arduino |
| v4.1 SmoothTrack | Pixel-to-angle control (no depth model), SORT tracker, ACK handshake | PC, Logitech Brio, Arduino |
| **v4.2 SeamlessTrack (this repo)** | 2-axis pan-tilt, servo node rewritten in C++, WATCH ↔ DETECT_TRACK state machine | PC, Logitech Brio, Arduino |
| v4.3 SensorField | PIR wake-up, day/night patterns (A/B/C), CI and simulation tests | PC, Brio or IR camera, Arduino, PIR |
| v4.4 Jetson Tracker | Runs on Jetson Orin Nano, TensorRT FP16 (about 10 ms per frame) | Jetson Orin Nano, IR camera, Arduino, PIR |

## License

MIT. See [LICENSE](LICENSE). The Arduino runs Telemetrix4Arduino (GNU AGPL v3, https://github.com/MrYsLab/Telemetrix4Arduino), which is not included here.
