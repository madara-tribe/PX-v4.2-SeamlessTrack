#!/usr/bin/env bash
set -e

ros2 launch px3_launch px3_system_launch.py \
  device_path:=/dev/video2 \
  serial_port:=/dev/ttyACM0 \
  Xcenter_deg:=30 \
  Ycenter_deg:=20 \
  save_frames:=true \
  thirds_target_:=center \
  preprocess_enable:=false \
  xmax:=170 xmin:=2 \
  ymax:=40 ymin:=2


