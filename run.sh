#!/usr/bin/env bash
set -e

ros2 launch px3_launch px3_system_launch.py \
  device_path:=/dev/video2 \
  serial_port:=/dev/ttyACM0 \
  Xcenter_deg:=90 \
  Ycenter_deg:=70 \
  Xcenter_deg2:=90 \
  Ycenter_deg2:=70 \
  save_frames:=true \
  thirds_target_:=auto \
  preprocess_enable:=false \
  ymax:=100 ymin:=40


