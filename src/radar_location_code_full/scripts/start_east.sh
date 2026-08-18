#!/usr/bin/env bash
set -euo pipefail

source /opt/ros/humble/setup.bash
source /home/ricky/ros2_ws/src/install/setup.bash

exec ros2 launch radar_loc real_radar.launch.py \
  corner:="${RADAR_CORNER:-se}" \
  lidar_ip:="${LIDAR_IP:-192.168.0.220}" \
  show_view:=false \
  rviz_enabled:=false \
  serial_enabled:=true \
  serial_port:="${SERIAL_PORT:-/dev/ttyUSB0}" \
  serial_baud:="${SERIAL_BAUD:-115200}" \
  color_enabled:=true \
  color_camera_device:="${CAMERA_DEVICE:-/dev/video0}" \
  color_field_side:=east \
  color_roi_mode:=load \
  color_show_view:=false
