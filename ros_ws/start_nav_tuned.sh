#!/usr/bin/env bash
set -eo pipefail

cd /home/ubuntu/navigation_2025/ros_ws
MAP_NAME="${1:-lab_20260826_01}"
MAP_ROOT="/home/ubuntu/navigation_2025/ros_ws/src/pb2025_sentry_nav/pb2025_nav_bringup"
MAP_YAML="${MAP_ROOT}/map/reality/${MAP_NAME}.yaml"
MAP_PGM="${MAP_ROOT}/map/reality/${MAP_NAME}.pgm"
MAP_PCD="${MAP_ROOT}/pcd/reality/${MAP_NAME}.pcd"

for required_file in "${MAP_YAML}" "${MAP_PGM}" "${MAP_PCD}"; do
  if [[ ! -s "${required_file}" ]]; then
    echo "Missing or empty map file: ${required_file}" >&2
    exit 1
  fi
done

export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
unset LD_LIBRARY_PATH
source install/setup.bash

exec ros2 launch pb2025_nav_bringup rm_navigation_reality_launch.py \
  world:="${MAP_NAME}" \
  slam:=False \
  use_rviz:=False \
  use_robot_state_pub:=True
