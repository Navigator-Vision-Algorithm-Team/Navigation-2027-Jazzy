#!/usr/bin/env bash
set -eo pipefail

cd /home/ubuntu/navigation_2025/ros_ws
export DISPLAY=:0
export XAUTHORITY=/run/user/1000/gdm/Xauthority
export DBUS_SESSION_BUS_ADDRESS=unix:path=/run/user/1000/bus
export LIBGL_ALWAYS_SOFTWARE=1
unset LD_LIBRARY_PATH
source install/setup.bash

exec ros2 launch pb2025_nav_bringup rviz_launch.py \
  namespace:=red_standard_robot1
