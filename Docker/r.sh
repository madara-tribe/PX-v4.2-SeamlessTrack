# bin/bash
BRIO_DEV="/dev/video2"
ARDUINO_DEV="/dev/ttyACM0"
# Check if Arduino and CAM device exists

docker run -it --rm \
  --net=host \
  --privileged \
  --env="DISPLAY=$DISPLAY" \
  --group-add video \
  -v /home/hagi/Downloads/place/:/ros2_ws \
  test:latest
  #--device=/dev/video-cam:$CAMERA_DEV \
  #--group-add video \
# v4l2-ctl --list-devices
