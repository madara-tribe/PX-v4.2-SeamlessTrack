#!/usr/bin/env bash
set -e

# Launch px system with WATCH -> DETECT+TRACK -> COOLDOWN flow
# WATCH (low power): low fps/low res + frame-diff motion trigger
# ACTIVE: normal fps/res where YOLO runs

ros2 launch px3_launch px3_system_launch.py \
  camera_path:=/dev/video2 \
  serial_port:=/dev/ttyACM0 \
  baudrate:=115200 \
  x_center_deg:=90.0 \
  y_center_deg:=30.0 \
  xmax:=170.0 xmin:=20.0 \
  ymax:=100.0  ymin:=10.0 \
  thirds_target:=center \
  preprocess_enable:=false \
  save_frames:=false \
  record_video:=true \
  watch_width:=320 \
  watch_height:=240 \
  watch_fps:=2.0 \
  motion_diff_thresh:=25 \
  motion_ratio_thresh:=0.01 \
  motion_min_frames:=2 \
  active_width:=1920 \
  active_height:=1080 \
  active_fps:=30.0 \
  lost_max_frames:=30 \

