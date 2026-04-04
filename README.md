# PX — Autonomous Pan-Tilt Person Tracker

> **Day Pattern-A**: Single RGB camera, motion-triggered wake-up, YOLOv7-Tiny + PD servo control  
> Platform: Raspberry Pi 5 · ROS 2 · ONNX Runtime · Telemetrix Serial

---

## Overview

PX is a self-contained pan-tilt camera tracking system that detects and follows people in real time. In **Day Pattern-A**, a single Raspberry Pi Camera V3 (RGB) handles both low-power motion detection and full-resolution YOLO inference. Two ROS 2 nodes run together in one process:

| Node | Class | Role |
|------|-------|------|
| `px2` | `OnnxInferenceNode` | Camera capture, motion detection, YOLO inference, PD servo control |
| `px3` | `Px3ServoNode` | Serial driver for pan-tilt servos via Telemetrix protocol |

---

## State Machine

```
┌──────────────────────────────────────────────────────────┐
│  WATCH  (320×240 @ 2 fps)                                │
│  Frame-differencing motion detection (low CPU load)      │
└──────────────────┬───────────────────────────────────────┘
                   │ motion detected  OR  px_wakeup=True
                   ▼
┌──────────────────────────────────────────────────────────┐
│  DETECT+TRACK  (1920×1080 @ 30 fps)                      │
│  YOLOv7-Tiny inference → PD control → servo command      │
└──────────────────┬───────────────────────────────────────┘
                   │ no detection for lost_max_frames frames
                   └──────────────────────────────────────▶ WATCH
```

---

## Repository Structure

```
.
├── custom_msgs/                       # ROS 2 message definitions
│   └── msg/AbsResult.msg              #   x_angle, y_angle (float32)
├── px2/                               # Main inference package
│   ├── src/
│   │   ├── inference.cpp              #   OnnxInferenceNode: state machine, PD control
│   │   └── yolo_inference.cpp         #   YoloDetect: ONNX session, pre/postprocess
│   ├── include/
│   │   ├── inference.h
│   │   ├── yolo_inference.h
│   │   ├── control/axis_pd_controller.hpp
│   │   └── vision/                    #   calibration, bbox, thirds, capture utils
│   ├── weights/
│   │   ├── yolov7Tiny_640_640.onnx    #   COCO-pretrained model (640×640 input)
│   │   └── calib_result.yaml          #   Camera K matrix + D distortion coefficients
│   └── test/                          #   Calibration & servo test scripts
├── px3/                               # Servo driver package
│   └── src/px3_servo_node.cpp         #   TelemetrixSerial + Px3ServoNode
└── px3_launch/
    └── launch/px3_system_launch.py    #   System launch file
```

---

## Hardware Requirements

- **Raspberry Pi 5** (4 GB or 8 GB)
- **Raspberry Pi Camera V3** (RGB, CSI)
- **Pan-tilt servo mount** — standard PWM servos on pins X=10, Y=9
- **Arduino-compatible MCU** running Telemetrix firmware, connected via USB (`/dev/ttyACM0`)

---

## Build

```bash
cd /ros2_ws

colcon build --packages-select custom_msgs
source install/setup.bash

colcon build --packages-select px3
source install/setup.bash

colcon build --packages-select px2
source install/setup.bash

colcon build --packages-select px3_launch
source install/setup.bash
```

> `px3` is compiled into the `px2` binary. Both nodes run in the same process via `MultiThreadedExecutor`.

---

## Run

**Default launch:**
```bash
ros2 launch px3_launch px3_system_launch.py
```

**Custom parameters:**
```bash
ros2 launch px3_launch px3_system_launch.py \
  camera_path:=/dev/video0 \
  serial_port:=/dev/ttyACM0 \
  x_center_deg:=90.0 \
  y_center_deg:=60.0 \
  xmax:=180.0 xmin:=0.0 \
  ymax:=90.0  ymin:=20.0 \
  lost_max_frames:=15 \
  thirds_target:=center \
  save_frames:=false
```

---

## Launch Parameters

### Camera
| Parameter | Default | Description |
|-----------|---------|-------------|
| `camera_path` | `/dev/video2` | V4L2 device path |
| `watch_width` | `320` | Frame width in WATCH mode |
| `watch_height` | `240` | Frame height in WATCH mode |
| `watch_fps` | `2.0` | Capture FPS in WATCH mode |

### Motion Detection
| Parameter | Default | Description |
|-----------|---------|-------------|
| `motion_diff_thresh` | `25` | Pixel intensity threshold for absdiff (0–255) |
| `motion_ratio_thresh` | `0.01` | Minimum ratio of changed pixels to trigger wakeup |
| `motion_min_frames` | `2` | Consecutive frames with motion required before wakeup |

### Tracking
| Parameter | Default | Description |
|-----------|---------|-------------|
| `lost_max_frames` | `15` | Frames without detection before returning to WATCH |
| `thirds_target` | `center` | Horizontal target: `center`, `left`, or `right` |
| `save_frames` | `false` | Save annotated debug PNGs to `px2/data/` |

### Servo Range
| Parameter | Default | Description |
|-----------|---------|-------------|
| `xmax` / `xmin` | `350.0` / `0.0` | Yaw angle limits (degrees) |
| `ymax` / `ymin` | `90.0` / `20.0` | Pitch angle limits (degrees) |
| `x_center_deg` | `30.0` | Yaw home position |
| `y_center_deg` | `20.0` | Pitch home position |

### Serial
| Parameter | Default | Description |
|-----------|---------|-------------|
| `serial_port` | `/dev/ttyACM0` | Telemetrix Arduino serial port |
| `baudrate` | `115200` | Serial baud rate |

---

## ROS 2 Topics

| Topic | Type | Direction | Description |
|-------|------|-----------|-------------|
| `inference` | `custom_msgs/AbsResult` | px2 → px3 | Absolute servo angles |
| `px3_ack` | `std_msgs/Bool` | px3 → px2 | ACK after servo command |
| `px3_ready` | `std_msgs/Bool` | px3 → px2 | Latched: hardware ready |
| `px_wakeup` | `std_msgs/Bool` | external | Force DETECT+TRACK mode |

**Force wakeup from terminal:**
```bash
ros2 topic pub --once /px_wakeup std_msgs/msg/Bool '{data: true}'
```

---

## Camera Calibration

The system requires a calibration file at `px2/weights/calib_result.yaml` matching the active resolution (default 1920×1080):

```bash
python3 px2/test/single_calibrate.py
```

> Recalibrate if `active_width` or `active_height` is changed.

---

## YOLO Model

| Property | Value |
|----------|-------|
| File | `px2/weights/yolov7Tiny_640_640.onnx` |
| Input | 640×640 letterboxed, RGB, float32 |
| Backend | ONNX Runtime CPU |
| Training data | COCO (80 classes) |
| Target class | `person` (configurable via `TARGET` in `yolo_inference.cpp`) |
| Confidence threshold | 0.25 (ACCURACY define) |

---

## PD Controller

Gains are defined in `inference.h`. Recompile to change:

| Constant | Default | Effect |
|----------|---------|--------|
| `kp_yaw_` / `kp_pitch_` | `0.6` | Proportional gain — higher = faster centering |
| `kd_yaw_` / `kd_pitch_` | `0.6` | Derivative gain — dampens overshoot |
| `MAX_STEP` | `5.0 deg/frame` | Maximum per-frame servo movement |
| `kTargetYRatio` | `0.5` | Vertical target (0.5 = frame center) |

---

## Roadmap

- [ ] Jetson Orin migration + TensorRT engine export
- [ ] Night Pattern-B: YOLO11n fine-tuned on LLVIP infrared dataset
- [ ] RT-DETRv2-S transformer detection pipeline
- [ ] PIR sensor hardware wakeup trigger (Method 3)
- [ ] Domain-specific fine-tuning on PX-environment data

---

## License

See `LICENSE` for details.
